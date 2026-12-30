#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#include <wrl/client.h>

#include <cmath>
#include <algorithm>
#include <cstdint>
#include <map>
#include <cstring>
#include <stdexcept>
#include <voxengine/gpu/d3d11.h>

namespace veng {
namespace {
using Microsoft::WRL::ComPtr;
void Check(HRESULT hr, const char* op) {
  if (FAILED(hr)) throw std::runtime_error(std::string(op) + " failed, HRESULT " +
                                           std::to_string(static_cast<unsigned long>(hr)));
}

struct MotionLimits {
  float band, courant;
  uint32_t side, cells;
};
static_assert(sizeof(MotionLimits)==16);

constexpr char kernel[] = R"(
StructuredBuffer<float> tiles : register(t0);
RWStructuredBuffer<float> result : register(u0);
cbuffer Limits : register(b0) { float band; float courant; uint side; uint cells; };
[numthreads(128,1,1)]
void step(uint3 tid : SV_DispatchThreadID) {
  uint i = tid.x;
  if (i >= cells) return;
  uint pitch = side + 2, slice = pitch*pitch, halo = slice*pitch;
  uint base = tid.y*(cells + halo);
  uint c = base + slice*(1 + i/(side*side)) + pitch*(1 + (i/side)%side) + 1 + i%side;
  float k = tiles[base + halo + i];
  float s = k >= 0.0 ? 1.0 : -1.0;
  float center = tiles[c];
  float3 left = float3(tiles[c-slice], tiles[c-pitch], tiles[c-1]);
  float3 right = float3(tiles[c+slice], tiles[c+pitch], tiles[c+1]);
  float3 up = max(0.0, max(s*(center-left), s*(center-right)));
  result[tid.y*cells + i] = clamp(center - k*sqrt(dot(up,up)), -band, band);
}
)";
constexpr char residentKernel[] = R"(
StructuredBuffer<float> values : register(t0);
StructuredBuffer<uint> adjacent : register(t1);
RWStructuredBuffer<float> result : register(u0);
cbuffer Limits : register(b0) { float band; float courant; uint side; uint cells; };
float neighbor(uint slot, uint local) {
  uint base = adjacent[slot];
  if (base == 0xffffffffu) return band;
  return values[base+local];
}
[numthreads(128,1,1)]
void advance(uint3 tid : SV_DispatchThreadID) {
  uint i=tid.x, k=tid.y*6, c=tid.y*cells+i;
  if (i >= cells) return;
  uint planeSize=side*side, last=side-1;
  uint x=i/planeSize, y=(i/side)%side, z=i%side;
  float center=values[c];
  float3 left, right;
  left.x  = x==0    ? neighbor(k,  i+last*planeSize) : values[c-planeSize];
  right.x = x==last ? neighbor(k+1,i-last*planeSize) : values[c+planeSize];
  left.y  = y==0    ? neighbor(k+2,i+last*side) : values[c-side];
  right.y = y==last ? neighbor(k+3,i-last*side) : values[c+side];
  left.z  = z==0    ? neighbor(k+4,i+last) : values[c-1];
  right.z = z==last ? neighbor(k+5,i-last) : values[c+1];
  float s=courant>=0 ? 1.0 : -1.0;
  float3 up=max(0.0,max(s*(center-left),s*(center-right)));
  result[c]=clamp(center-courant*sqrt(dot(up,up)), -band, band);
}
)";
}  // namespace

struct D3D11NormalMotion::Impl {
  ComPtr<ID3D11Device> device;
  ComPtr<ID3D11DeviceContext> context;
  ComPtr<ID3D11ComputeShader> shader;
  ComPtr<ID3D11ComputeShader> residentShader;
  ComPtr<ID3D11Buffer> input, output, staging, constants;
  ComPtr<ID3D11ShaderResourceView> srv;
  ComPtr<ID3D11UnorderedAccessView> uav;
  std::string name;
  UINT capacity = 0, tileBytes = 0;

  Impl() {
    const D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
    Check(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, &level, 1,
                            D3D11_SDK_VERSION, &device, nullptr, &context), "D3D11CreateDevice");
    ComPtr<IDXGIDevice> dxgi;
    ComPtr<IDXGIAdapter> adapter;
    DXGI_ADAPTER_DESC info{};
    Check(device.As(&dxgi), "DXGI device");
    Check(dxgi->GetAdapter(&adapter), "GetAdapter");
    Check(adapter->GetDesc(&info), "GetDesc");
    char utf8[512]{};
    WideCharToMultiByte(CP_UTF8, 0, info.Description, -1, utf8, sizeof(utf8), nullptr, nullptr);
    name = utf8;
    ComPtr<ID3DBlob> code, errors;
    const auto hr = D3DCompile(kernel, sizeof(kernel)-1, "normal_motion", nullptr, nullptr,
                               "step", "cs_5_0", D3DCOMPILE_ENABLE_STRICTNESS, 0, &code, &errors);
    if (FAILED(hr) && errors)
      throw std::runtime_error(static_cast<const char*>(errors->GetBufferPointer()));
    Check(hr, "D3DCompile");
    Check(device->CreateComputeShader(code->GetBufferPointer(), code->GetBufferSize(),
                                      nullptr, &shader), "CreateComputeShader");
    D3D11_BUFFER_DESC desc{};
    desc.ByteWidth = 16;
    desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    Check(device->CreateBuffer(&desc,nullptr,&constants), "constant buffer");
  }

  void Reserve(UINT count, UINT inputBytes, UINT outputBytes) {
    if (count <= capacity && tileBytes == inputBytes) return;
    tileBytes = inputBytes;
    capacity = 0;
    srv.Reset(); uav.Reset();
    D3D11_BUFFER_DESC desc{};
    desc.ByteWidth = count * inputBytes;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    desc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
    desc.StructureByteStride = 4;
    Check(device->CreateBuffer(&desc,nullptr,input.ReleaseAndGetAddressOf()), "input buffer");
    Check(device->CreateShaderResourceView(input.Get(),nullptr,&srv), "input view");
    desc.ByteWidth = count * outputBytes;
    desc.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
    Check(device->CreateBuffer(&desc,nullptr,output.ReleaseAndGetAddressOf()), "output buffer");
    Check(device->CreateUnorderedAccessView(output.Get(),nullptr,&uav), "output view");
    desc.BindFlags = desc.MiscFlags = desc.StructureByteStride = 0;
    desc.Usage = D3D11_USAGE_STAGING;
    desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    Check(device->CreateBuffer(&desc,nullptr,staging.ReleaseAndGetAddressOf()), "readback buffer");
    capacity = count;
  }
};

D3D11NormalMotion::D3D11NormalMotion() : impl_(std::make_unique<Impl>()) {}
D3D11NormalMotion::~D3D11NormalMotion() = default;
const std::string& D3D11NormalMotion::DeviceName() const { return impl_->name; }

void D3D11NormalMotion::CheckSize(std::size_t count,uint32_t cells) {
  if (count>UINT32_MAX/sizeof(float)/cells || (cells+127)/128>65535)
    throw std::length_error("D3D11 tile buffer or dispatch limit exceeded");
}

void D3D11NormalMotion::RunBatch(const void* input,void* output,uint32_t n,
    uint32_t side,uint32_t cells,uint32_t tileBytes,float band) {
  auto& d = *impl_;
  const auto bytes = cells * uint32_t(sizeof(float));
  d.Reserve(n,tileBytes,bytes);
  auto* c = d.context.Get();
  const MotionLimits limits{band,0,side,cells};
  const D3D11_BOX region{0,0,0,n*tileBytes,1,1};
  c->UpdateSubresource(d.constants.Get(), 0, nullptr, &limits, 0, 0);
  c->UpdateSubresource(d.input.Get(), 0, &region, input, 0, 0);
  c->CSSetShader(d.shader.Get(), nullptr, 0);
  c->CSSetConstantBuffers(0, 1, d.constants.GetAddressOf());
  c->CSSetShaderResources(0, 1, d.srv.GetAddressOf());
  c->CSSetUnorderedAccessViews(0, 1, d.uav.GetAddressOf(), nullptr);
  c->Dispatch((cells+127)/128, n, 1);
  c->ClearState();
  const D3D11_BOX range{0,0,0,n*bytes,1,1};
  c->CopySubresourceRegion(d.staging.Get(), 0, 0, 0, 0, d.output.Get(), 0, &range);
  D3D11_MAPPED_SUBRESOURCE mapped{};
  Check(c->Map(d.staging.Get(), 0, D3D11_MAP_READ, 0, &mapped), "readback");
  std::memcpy(output, mapped.pData, n * bytes);
  c->Unmap(d.staging.Get(), 0);
}

void D3D11NormalMotion::RunResident(void* data,const std::vector<uint32_t>& links,
    uint32_t count,uint32_t side,uint32_t cells,uint32_t steps,float band,float courant) {
  auto& d=*impl_;
  if (!d.residentShader) {
    ComPtr<ID3DBlob> code,errors;
    const auto hr=D3DCompile(residentKernel,sizeof(residentKernel)-1,"resident_motion",nullptr,
        nullptr,"advance","cs_5_0",D3DCOMPILE_ENABLE_STRICTNESS,0,&code,&errors);
    if (FAILED(hr) && errors)
      throw std::runtime_error(static_cast<const char*>(errors->GetBufferPointer()));
    Check(hr,"compile resident shader");
    Check(d.device->CreateComputeShader(code->GetBufferPointer(),code->GetBufferSize(),nullptr,
                                       &d.residentShader),"create resident shader");
  }
  struct Buffer {
    ComPtr<ID3D11Buffer> buffer;
    ComPtr<ID3D11ShaderResourceView> read;
    ComPtr<ID3D11UnorderedAccessView> write;
  };
  const auto create=[&](UINT bytes,const void* initial,bool writable) {
    Buffer b;
    D3D11_BUFFER_DESC desc{};
    desc.ByteWidth=bytes;
    desc.StructureByteStride=4;
    desc.MiscFlags=D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
    desc.BindFlags=D3D11_BIND_SHADER_RESOURCE;
    if (writable) desc.BindFlags|=D3D11_BIND_UNORDERED_ACCESS;
    D3D11_SUBRESOURCE_DATA content{initial,0,0};
    Check(d.device->CreateBuffer(&desc,initial ? &content : nullptr,&b.buffer),"resident buffer");
    Check(d.device->CreateShaderResourceView(b.buffer.Get(),nullptr,&b.read),"resident SRV");
    if (writable)
      Check(d.device->CreateUnorderedAccessView(b.buffer.Get(),nullptr,&b.write),"resident UAV");
    return b;
  };
  const UINT bytes=count*cells*uint32_t(sizeof(float));
  auto current=create(bytes,data,true);
  auto next=create(bytes,nullptr,true);
  auto neighbors=create(count*6*4,links.data(),false);
  D3D11_BUFFER_DESC desc{};
  desc.ByteWidth=bytes;
  desc.Usage=D3D11_USAGE_STAGING;
  desc.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
  ComPtr<ID3D11Buffer> staging;
  Check(d.device->CreateBuffer(&desc,nullptr,&staging),"resident readback");
  const MotionLimits constants{band,courant,side,cells};
  auto* c=d.context.Get();
  c->UpdateSubresource(d.constants.Get(),0,nullptr,&constants,0,0);
  c->CSSetShader(d.residentShader.Get(),nullptr,0);
  c->CSSetConstantBuffers(0,1,d.constants.GetAddressOf());
  c->CSSetShaderResources(1,1,neighbors.read.GetAddressOf());
  ID3D11ShaderResourceView* noInput=nullptr;
  ID3D11UnorderedAccessView* noOutput=nullptr;
  for (unsigned step=0;step<steps;++step) {
    c->CSSetShaderResources(0,1,current.read.GetAddressOf());
    c->CSSetUnorderedAccessViews(0,1,next.write.GetAddressOf(),nullptr);
    c->Dispatch((cells+127)/128,count,1);
    c->CSSetShaderResources(0,1,&noInput);
    c->CSSetUnorderedAccessViews(0,1,&noOutput,nullptr);
    std::swap(current,next);
  }
  c->ClearState();
  c->CopyResource(staging.Get(),current.buffer.Get());
  D3D11_MAPPED_SUBRESOURCE mapped{};
  Check(c->Map(staging.Get(),0,D3D11_MAP_READ,0,&mapped),"resident map");
  std::memcpy(data,mapped.pData,bytes);
  c->Unmap(staging.Get(),0);
}
}  // namespace veng

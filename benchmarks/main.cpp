#include <voxengine/field/adapt/sparse_grid.h>
#include <voxengine/field/ops/distance.h>
#include <voxengine/field/ops/measure.h>
#include <voxengine/field/ops/mesh.h>
#include <voxengine/field/ops/morphology.h>
#include <voxengine/field/ops/pyramid.h>
#include <voxengine/geom/signed_distance2.h>
#include <voxengine/io/sparse_grid.h>
#include <voxengine/levelset/motion.h>
#include <voxengine/levelset/narrow_band.h>
#include <voxengine/levelset/redistance.h>
#include <voxengine/math/angular_integral.h>
#include <voxengine/solver/multigrid.h>
#include <voxengine/solver/pcg.h>
#ifdef VOXENGINE_BENCH_D3D11
#include <voxengine/gpu/d3d11.h>
#endif

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#endif

namespace {
using Clock = std::chrono::steady_clock;

std::uint64_t PeakBytes() {
#ifdef _WIN32
  PROCESS_MEMORY_COUNTERS info{};
  if (!GetProcessMemoryInfo(GetCurrentProcess(), &info, sizeof(info)))
    throw std::runtime_error("cannot measure peak working set");
  return info.PeakWorkingSetSize;
#else
  rusage info{};
  if (getrusage(RUSAGE_SELF, &info)) throw std::runtime_error("getrusage failed");
#ifdef __APPLE__
  return info.ru_maxrss;
#else
  return static_cast<std::uint64_t>(info.ru_maxrss) * 1024;
#endif
#endif
}

struct Result {
  std::size_t items;
  double checksum;
  double error;
  int iterations = 0;
  std::uint64_t encodedBytes = 0;
};

Result Grid(int n, bool porous) {
  const int total = n * n * n;
  std::vector<int> index(total, -1);
  int count = 0;
  for (int i = 0; i < total; ++i) {
    const int x = i % n, y = i / n % n, z = i / (n * n);
    if (!porous || (z % 8 == 0 && y % 4 < 2) || (x % 8 < 2 && y % 8 < 2) ||
        (z % 8 == 4 && x % 4 < 2)) index[i] = count++;
  }
  std::vector<veng::GridStencil3> rows(count);
  std::vector<double> exact(count), rhs(count);
  for (int cell = 0; cell < total; ++cell) {
    const int i = index[cell];
    if (i < 0) continue;
    exact[i] = 1 + (cell % n + 2.0 * (cell / n % n) - cell / (n * n)) / n;
    rows[i].diagonal += 0.25;
    int stride = 1;
    for (int a = 0; a < 3; ++a, stride *= n) {
      if (cell / stride % n == n - 1) continue;
      const int j = index[cell + stride];
      if (j < 0) continue;
      const double w = porous && a == 2 ? 0.1 : 1.0;
      rows[i].positive[a] = w;
      rows[i].diagonal += w;
      rows[j].diagonal += w;
    }
  }
  veng::Multigrid3 system({std::size_t(n), std::size_t(n), std::size_t(n)}, index, std::move(rows));
  system.Multiply(exact, rhs);
  const auto solved = veng::SolvePcg(system, std::move(rhs), 200, 1e-10);
  if (solved.status != veng::PcgStatus::Converged) throw std::runtime_error("PCG failed");
  double error = 0, checksum = 0;
  for (int i = 0; i < count; ++i) {
    error = std::max(error, std::abs(solved.solution[i] - exact[i]));
    checksum += solved.solution[i];
  }
  if (!(error < 1e-7)) throw std::runtime_error("solution exceeds tolerance");
  return {static_cast<std::size_t>(count), checksum, error, solved.iterations};
}

Result Contour(int side, bool stripes) {
  const int width = side * 8;
  const auto sample = [=](int x, int y) {
    if (stripes) return (3*x + 5*y + 16) % 16 < 6 ? 1.f : 0.f;
    const int dx = x - width/2, dy = y - width/2;
    return dx*dx + dy*dy < width*width/9 ? 1.f : 0.f;
  };
  double sum = 0;
  for (int y = 0; y < width; ++y)
    for (int x = 0; x < width; ++x) {
      const auto d = veng::InitialSignedDistance2(sample, x, y, 0.5f, 2.f);
      if ((d < 0) != (sample(x,y) > 0)) throw std::runtime_error("contour sign mismatch");
      sum += d;
    }
  return {std::size_t(width) * width, sum, 0};
}

Result Angles(int n) {
  constexpr double turn = 6.283185307179586;
  double sum = 0, error = 0;
  for (int i = 0; i < n*n; ++i) {
    const auto result = veng::IntegrateAngle(i * 0.002, turn, 16, {0.02, 0.5, 0.001},
        [](double a) { return veng::AngularSample{1 + std::cos(a), 1}; });
    sum += result.value;
    error = (std::max)(error, std::abs(result.value - 1));
  }
  if (!(error < 0.005)) throw std::runtime_error("angular integral exceeds tolerance");
  return {std::size_t(n)*n, sum, error};
}

using Field = veng::SparseGrid3<float>;

Result GridRoundTrip(int n, bool compress) {
  Field data;
  Field::Block block;
  for (int i = 0; i < n * n; ++i) {
    if (i % 8) block.Fill(static_cast<float>(i + 1));
    else for (uint32_t j = 0; j < Field::Block::TOTAL_CELLS; ++j) block[j] = static_cast<float>(j + 1);
    data.SetBlock({i - n*n/2, i % 2 ? -100000000 : 100000000, 0}, block);
  }
  std::stringstream bytes(std::ios::in | std::ios::out | std::ios::binary);
  veng::WriteSparseGrid(bytes, data, compress);
  const auto size = static_cast<std::uint64_t>(bytes.tellp());
  double sum = 0;
  std::size_t count = 0;
  veng::VisitSparseBlocks<Field>(bytes, [&](const Field&, auto key, const auto& tile) {
    const auto* original = data.FindBlock(key);
    if (!original || original->Data() != tile.Data()) throw std::runtime_error("bad stream");
    ++count;
    sum += tile[0];
  });
  if (count != data.BlockCount()) throw std::runtime_error("incomplete stream");
  return {data.ActiveCount(), sum, 0, 0, size};
}

Result Distances(int n) {
  const auto side=std::size_t(n);
  std::vector<uint8_t> seeds(side*side*side);
  seeds[0]=1;
  const auto distances=veng::EuclideanDistance<3>(seeds,{side,side,side},{1,1,1});
  double sum=0;
  for (double x : distances) sum+=x;
  const auto error=std::abs(distances.back()-std::sqrt(3.)*(n-1));
  if (error>1.e-10) throw std::runtime_error("distance mismatch");
  return {distances.size(),sum,error};
}

Result Sparse(const std::string& name, int n) {
  if ((name == "mesh" && n > 64) || (name == "redistance" && n > 128))
    throw std::invalid_argument("side limit is 64 for mesh and 128 for redistance");
  const auto a = veng::SphereSdf<Field>({0,0,0}, n/2.0 + 0.25, 1, 4);
  Field result;
  if (name=="pyramid") {
    const auto levels=veng::GridPyramid3(a,4);
    if (levels.back().Spacing()!=8) throw std::runtime_error("incorrect pyramid");
    const auto integral=[](const Field& field) {
      double sum=0;
      field.ForEachActive([&](auto,float v){sum+=double(v)-field.OutsideValue();});
      return sum*std::pow(field.Spacing(),3);
    };
    const double value=integral(levels.back());
    const double error=std::abs(value/integral(a)-1.);
    if (!(error<1.e-5)) throw std::runtime_error("pyramid integral mismatch");
    return {levels.back().ActiveCount(),value,error};
  } else if (name=="band") {
    const veng::NarrowBand3<Field> band(a,1.5f);
    if (band.Sample({})!=-1.5f) throw std::runtime_error("lost deep interior");
    return {band.BandSamples(),double(band.InteriorRuns()),0};
  } else if (name=="measure") {
    auto m=veng::MeasureVoxels3(a,[](float x){return x<0;});
    if (m.volume!=double(m.cells) || !(m.area>0)) throw std::runtime_error("bad measure");
    return {m.cells,m.area,0};
  } else if (name=="morphology") {
    auto mask=veng::MapSparse<veng::SparseGrid3<uint8_t>>(a,[](float x)->uint8_t{return x<0;});
    const auto grown=veng::MorphMask3(mask,veng::Morphology::Dilate);
    if (grown.ActiveCount()<=mask.ActiveCount()) throw std::runtime_error("failed dilation");
    return {grown.ActiveCount(),double(mask.ActiveCount()),0};
  } else if (name=="filter" || name=="incremental") {
    const auto method=veng::GridFilter3::Gaussian;
    result=veng::FilterGrid3(a,method);
    const int edits=8;
    auto before=a;
    for (int i=0;i<edits;++i) {
      auto after=before;
      after.Set({n/2,0,0},float(i)*0.125f);
      if (name=="filter") result=veng::FilterGrid3(after,method);
      else veng::UpdateFilterGrid3(result,after,veng::ChangedBlocks3(before,after),method);
      before=std::move(after);
    }
  } else if (name == "boolean") {
    auto b = veng::SphereSdf<Field>({n/2.0,0,0}, n/3.0, 1, 4);
    result = veng::BooleanSdf(a, b, veng::SparseBoolean::Difference);
    if (result.Sample({n/2,0,0}) <= 0) throw std::runtime_error("subtraction failed");
  } else if (name == "resample") {
    result = veng::ResampleGrid3(a, 0.75);
  } else if (name == "redistance") {
    result = veng::ReinitializeSdf(a, 3);
  } else if (name == "mesh") {
    result = veng::MeshToSdf<Field>(veng::ExtractSurface(a), 1, 1.5);
  } else if (name == "motion") {
    result = veng::EvolveSdf(a, 1, 1.75);
#ifdef VOXENGINE_BENCH_D3D11
  } else if (name == "motion_gpu") {
    veng::D3D11NormalMotion device;
    result = veng::AdvanceLevelSet(a, [](veng::Coord3i, double){ return 1.; }, 1, 1.75, device);
  } else if (name=="motion_resident") {
    veng::D3D11NormalMotion device;
    result=device.EvolveResident(a,1,1.75);
#endif
  } else throw std::invalid_argument("unknown benchmark");
  if (!(result.Sample({}) < 0 && result.Sample({n*2,0,0}) > 0))
    throw std::runtime_error("invalid surface");
  if (name.find("motion")==0 && result.Sample({n/2+1,0,0}) >= 0)
    throw std::runtime_error("motion failed");
  double sum = 0;
  result.ForEachActive([&](auto, float value) { sum += value; });
  return {result.ActiveCount(), sum, 0};
}

Result Run(const std::string& name, int n) {
  if (name == "grid" || name == "porous") return Grid(n, name == "porous");
  if (name == "disk" || name == "stripes") return Contour(n, name == "stripes");
  if (name == "angles") return Angles(n);
  if (name == "edt") return Distances(n);
  if (name == "raw" || name == "rle") return GridRoundTrip(n, name == "rle");
  return Sparse(name, n);
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 3) throw std::invalid_argument("usage: voxengine_bench CASE SIDE");
    const std::string name(argv[1]), side(argv[2]);
    int n = 0;
    const auto end = side.data() + side.size();
    const auto parsed = std::from_chars(side.data(), end, n);
    if (parsed.ec != std::errc() || parsed.ptr != end || n < 8 || n > 256)
      throw std::invalid_argument("side must be in [8, 256]");
    const auto start = Clock::now();
    const auto result = Run(name, n);
    const auto ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    if (!result.items || !std::isfinite(result.checksum)) throw std::runtime_error("invalid result");
    std::cout << std::setprecision(17) << "{\"case\":\"" << name << "\",\"side\":" << n
              << ",\"items\":" << result.items << ",\"ms\":" << ms
              << ",\"peak_bytes\":" << PeakBytes() << ",\"checksum\":" << result.checksum
              << ",\"error\":" << result.error << ",\"iterations\":" << result.iterations
              << ",\"encoded_bytes\":" << result.encodedBytes << "}\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

#include "sparse_check.hpp"
#include "voxengine/io/vsg1.h"
#include <sstream>

using namespace veng;

void ScalarBytes() {
  ValueEncoder out;
  out.Put(uint8_t{0xab});
  out.Put(uint16_t{0x1234});
  out.Put(uint32_t{0x56789abc});
  out.Put(uint64_t{0x0123456789abcdef});
  out.Put(1.0f);
  out.Put(-0.0);
  const VolumeBytes expected{
      0xab, 0x34, 0x12, 0xbc, 0x9a, 0x78, 0x56,
      0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01,
      0x00, 0x00, 0x80, 0x3f,
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80};
  Check(out.bytes == expected, "VSG1 little-endian scalar encoding");
}

void Encodings() {
  Grid::Block block;
  block.Fill(2);
  const auto test = [&](VolumeCompression mode, int tag) {
    const auto packed = volume_detail::Pack(block, mode);
    Check(packed[0] == tag, "wrong block codec");
    Check(volume_detail::Unpack<float>(packed, 4096) == block, "block decode");
    Reject<std::exception>([&] { volume_detail::Unpack<float>(packed, 128); });
  };
  test(VolumeCompression::Adaptive, 2);
  test(VolumeCompression::Raw, 0);
  block[2] = -1;
  test(VolumeCompression::Adaptive, 1);
  for (uint32_t i = 0; i < Grid::Block::TOTAL_CELLS; ++i) block[i] = static_cast<float>(i % 13);
  test(VolumeCompression::Adaptive, 0);
#ifdef VOXENGINE_WITH_ZSTD
  test(VolumeCompression::Zstd, 3);
#else
  Reject<std::invalid_argument>([&] { volume_detail::Pack(block, VolumeCompression::Zstd); });
#endif
  for (VolumeBytes bytes :
       {VolumeBytes{1, 0, 0}, VolumeBytes{1, 1, 2}, VolumeBytes{7}, VolumeBytes{0, 0}})
    Reject<std::runtime_error>([&] { volume_detail::Unpack<float>(bytes, 4096); });
}

std::string Save() {
  Grid grid(9);
  grid.Set({0, 0, 0}, 1);
  grid.Set({8, 0, 0}, 2);
  VolumeBuilder3 b;
  b.AddGrid("space", "a", grid);
  b.AddGrid("space", "b", grid);
  std::ostringstream output;
  WriteVolume(output, b.Build());
  return output.str();
}
void Lazy() {
  auto file = Save();
  file[4] ^= 1;
  auto stream = std::make_shared<std::istringstream>(file);
  auto volume = OpenVolume(stream);
  stream.reset();
  Check(volume.GetField<float>("b").Sample({}) == 1, "independent load");
  auto a = volume.GetField<float>("a");
  Check(a.Sample({8, 0, 0}) == 2, "selective block load");
  Reject<std::runtime_error>([&] { a.Sample({}); });
  Reject<std::runtime_error>([&] {
    std::istringstream in(file);
    ReadVolume(in);
  });
}

void UnknownType() {
  auto file = Save();
  const auto position = file.rfind("f32");
  Check(position != std::string::npos, "missing type tag");
  file.replace(position, 3, "xyz");
  VolumeBytes bytes(file.begin(), file.end());
  volume_detail::Cursor cursor{bytes, bytes.size() - 12};
  const auto size = cursor.Get<uint32_t>();
  VolumeBytes hash;
  volume_detail::Put(hash,
                     volume_detail::Checksum(VolumeBytes(bytes.end() - 12 - size, bytes.end() - 12)));
  std::copy(hash.begin(), hash.end(), file.end() - 8);
  auto volume = OpenVolume(std::make_shared<std::istringstream>(file));
  Check(volume.GetField<float>("a").Sample({}) == 1 && volume.Info("b").type == "xyz",
        "unknown field");
  Reject<std::invalid_argument>([&] { volume.GetField<float>("b"); });
  std::ostringstream out;
  WriteVolume(out, volume);
  Check(out.str() == file, "opaque round trip");
}

void Damage() {
  const auto file = Save();
  Check(file.substr(0, 4) == "VSG1" && file.substr(file.size() - 4) == "IDX1",
        "VSG1 header and index signatures");
  for (auto offset : {std::size_t{3}, file.size() - 1}) {
    auto wrongVersion = file;
    wrongVersion[offset] = '0';
    std::istringstream in(wrongVersion);
    Reject<std::runtime_error>([&] { ReadVolume(in); });
  }
  auto bad = file;
  bad[bad.size() - 13] ^= 1;
  for (auto bytes : {bad, file.substr(0, 7), file.substr(0, file.size() - 1), file + "x"}) {
    std::istringstream in(bytes);
    Reject<std::runtime_error>([&] { ReadVolume(in); });
  }
  for (VolumeLimits limits : {VolumeLimits{8}, VolumeLimits{4096, 1}, VolumeLimits{4096, 4096, 1}}) {
    std::istringstream in(file);
    Reject<std::exception>([&] { ReadVolume(in, limits); });
  }
  // Damage the layout while retaining a valid index checksum.
  const VolumeBytes bytes(file.begin(), file.end());
  volume_detail::Cursor cursor{bytes, bytes.size() - 12};
  const auto indexSize = cursor.Get<uint32_t>();
  const auto start = bytes.size() - 12 - indexSize;
  for (auto offset : {start + 4, start + 8 + 4 + 5, start + 8 + 4 + 5 + 4 + 12 + 8 + 96 + 4 + 8,
                      bytes.size() - 12 - 16}) {
    auto input = bytes;
    if (offset == start + 4)
      input[offset + 3] |= 0x80;
    else
      std::fill_n(input.begin() + offset, 4, uint8_t{0});
    VolumeBytes hash;
    volume_detail::Put(hash,
                       volume_detail::Checksum(VolumeBytes(input.begin() + start, input.end() - 12)));
    std::copy(hash.begin(), hash.end(), input.end() - 8);
    std::istringstream in(std::string(input.begin(), input.end()));
    Reject<std::runtime_error>([&] { ReadVolume(in); });
  }
}
int main() {
  ScalarBytes();
  Encodings();
  Lazy();
  Damage();
  UnknownType();
}

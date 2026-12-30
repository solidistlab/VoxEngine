#include "voxengine/io/volume_block.h"
#include <zstd.h>

namespace veng::volume_detail {
VolumeBytes CompressZstd(const VolumeBytes& raw) {
  VolumeBytes result(1 + ZSTD_compressBound(raw.size()));
  result[0] = 3;
  const auto size = ZSTD_compress(result.data() + 1, result.size() - 1, raw.data(), raw.size(), 3);
  if (ZSTD_isError(size)) throw std::runtime_error("VSG1 Zstd compression failed");
  result.resize(size + 1);
  return result;
}
VolumeBytes ExpandZstd(const VolumeBytes& packed, std::size_t limit) {
  const auto* data = packed.data() + 1;
  const auto bytes = packed.size() - 1;
  const auto size = ZSTD_getFrameContentSize(data, bytes);
  if (!size || size == ZSTD_CONTENTSIZE_UNKNOWN || size == ZSTD_CONTENTSIZE_ERROR || size > limit ||
      ZSTD_findFrameCompressedSize(data, bytes) != bytes)
    throw std::runtime_error("invalid VSG1 Zstd frame");
  VolumeBytes result(static_cast<std::size_t>(size));
  const auto count = ZSTD_decompress(result.data(), result.size(), data, bytes);
  if (ZSTD_isError(count) || count != size) throw std::runtime_error("invalid VSG1 Zstd data");
  return result;
}
}  // namespace veng::volume_detail

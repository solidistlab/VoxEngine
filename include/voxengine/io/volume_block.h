#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

#include "voxengine/core/block_layout.h"
#include "voxengine/io/value_codec.h"
#include "voxengine/tree/data/leaf_block.h"

namespace veng {

enum class VolumeCompression { Raw, Adaptive, Zstd };

namespace volume_detail {

#ifdef VOXENGINE_WITH_ZSTD
VolumeBytes CompressZstd(const VolumeBytes& raw);
VolumeBytes ExpandZstd(const VolumeBytes& packed, std::size_t limit);
#endif

template <class Read>
VolumeBytes PackCells(uint32_t cells, Read read, VolumeCompression compression) {
#ifndef VOXENGINE_WITH_ZSTD
  if (compression == VolumeCompression::Zstd) throw std::invalid_argument("Zstd support is disabled");
#endif
  ValueEncoder raw;
  raw.Put(uint8_t{0});
  ValueEncoder runs;
  runs.Put(uint8_t{1});
  std::size_t start = 1, width = 0;
  uint32_t length = 0;
  const auto flush = [&](std::size_t end) {
    if (length == cells) {
      runs.bytes[0] = 2;
      runs.bytes.insert(runs.bytes.end(), raw.bytes.begin() + start, raw.bytes.begin() + end);
    } else {
      while (length) {
        const auto n = (std::min)(length, uint32_t{UINT16_MAX});
        runs.Put(static_cast<uint16_t>(n));
        runs.bytes.insert(runs.bytes.end(), raw.bytes.begin() + start, raw.bytes.begin() + end);
        length -= n;
      }
    }
  };
  for (uint32_t i = 0; i < cells; ++i) {
    const auto pos = raw.bytes.size();
    raw.Put(read(i));
    if (raw.bytes.size() <= pos) throw std::invalid_argument("empty value encoding");
    if (raw.bytes.size() > (64u << 20)) throw std::length_error("VSG1 raw block too large");
    if (compression == VolumeCompression::Raw) continue;
    if (length &&
        (width != raw.bytes.size() - pos ||
         !std::equal(raw.bytes.begin() + pos, raw.bytes.end(), raw.bytes.begin() + start))) {
      flush(start + width);
      start = pos;
    }
    width = raw.bytes.size() - pos;
    ++length;
  }
  if (compression == VolumeCompression::Raw) return std::move(raw.bytes);
  flush(start + width);
#ifdef VOXENGINE_WITH_ZSTD
  if (compression == VolumeCompression::Zstd && runs.bytes[0] != 2) {
    auto packed = CompressZstd(raw.bytes);
    if (packed.size() < (std::min)(runs.bytes.size(), raw.bytes.size())) return packed;
  }
#endif
  return runs.bytes.size() < raw.bytes.size() ? std::move(runs.bytes) : std::move(raw.bytes);
}

template <class T, uint32_t Width>
VolumeBytes Pack(const LeafBlock<Width, T, 3>& block, VolumeCompression compression) {
  return PackCells(block.TOTAL_CELLS, [&](uint32_t i) -> const T& { return block[i]; }, compression);
}

template <class T, class Emit>
void DecodeRuns(const VolumeBytes& packed, std::size_t limit, uint32_t cells, Emit emit) {
  const VolumeBytes* bytes = &packed;
  if (packed.empty() || packed.size() > limit) throw std::runtime_error("invalid VSG1 block size");
#ifdef VOXENGINE_WITH_ZSTD
  VolumeBytes expanded;
  if (packed[0] == 3) {
    expanded = ExpandZstd(packed, limit);
    bytes = &expanded;
    if (expanded.empty() || expanded[0] != 0) throw std::runtime_error("invalid VSG1 Zstd block");
  }
#endif
  ValueDecoder input(*bytes);
  const auto codec = input.Get<uint8_t>();
  if (codec > 2) throw std::runtime_error("unsupported VSG1 block encoding");
  std::size_t remaining = limit;
  for (unsigned i = 0; i < cells;) {
    const unsigned n = codec == 0 ? 1u : codec == 2 ? cells : input.Get<uint16_t>();
    if (!n || n > cells - i) throw std::runtime_error("invalid VSG1 run length");
    const auto before = input.Remaining();
    const auto v = input.Get<T>();
    const auto size = before - input.Remaining();
    if (!size || size > remaining / n) throw std::length_error("VSG1 decoded block limit");
    remaining -= size * n;
    emit(i, n, v);
    i += n;
  }
  input.Finish();
}

template <class T, uint32_t Width = DefaultBlockSide>
LeafBlock<Width, T, 3> Unpack(const VolumeBytes& packed, std::size_t limit) {
  LeafBlock<Width, T, 3> result;
  DecodeRuns<T>(packed, limit, result.TOTAL_CELLS, [&](uint32_t i, uint32_t n, const T& v) {
    std::fill_n(result.Data().begin() + i, n, v);
  });
  return result;
}

}  // namespace volume_detail
}  // namespace veng

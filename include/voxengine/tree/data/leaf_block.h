#pragma once

#include <array>
#include <cassert>
#include <cstdint>
#include <functional>
#include <cstring>
#include <type_traits>
#include "voxengine/core/value_traits.h"
#include "voxengine/tree/data/node_header.h"

namespace veng {

/// Zero the whole payload in one pass after allocation.
struct ZeroInitializeLeafBlockTag {};

/// 2D or 3D block with a power-of-two side and Size^Dim cells.
template <uint32_t Size, typename LeafType, uint32_t Dim, typename HeaderType = NoHeader>
class LeafBlock : public HeaderMixin<HeaderType> {
  static_assert(Size > 0 && (Size & (Size - 1)) == 0, "Size must be a power of 2");
  static_assert(Dim == 2 || Dim == 3, "Dim must be 2 or 3");

public:
  using ValueType = LeafType;
  static constexpr uint32_t BLOCK_SIZE = Size;
  static constexpr uint32_t DIMENSION = Dim;
  static constexpr uint32_t TOTAL_CELLS = Dim == 2 ? Size * Size : Size * Size * Size;

  LeafBlock() : m_data{} {}

  explicit LeafBlock(ZeroInitializeLeafBlockTag) noexcept {
    static_assert(std::is_trivially_copyable_v<LeafType>);
    std::memset(m_data.data(), 0, sizeof(m_data));
  }

  /// Hash only the payload, by word or by element according to LeafValueTraits.
  size_t Hash() const {
    if constexpr (!LeafValueTraits<LeafType>::bytewise_equality) {
      size_t hash = 0;
      for (const auto& value : m_data) {
        const size_t element = LeafValueTraits<LeafType>::Hash(value);
        hash ^= element + size_t{0x9e3779b9u} + (hash << 6) + (hash >> 2);
      }
      return hash;
    } else {
      const auto* bytes = reinterpret_cast<const uint8_t*>(m_data.data());
      constexpr size_t size = TOTAL_CELLS * sizeof(LeafType);
      uint64_t h = 14695981039346656037ULL;
      size_t offset = 0;
      for (; offset + sizeof(uint64_t) <= size; offset += sizeof(uint64_t)) {
        uint64_t word;
        std::memcpy(&word, bytes + offset, sizeof(word));
        h = (h ^ word) * 1099511628211ULL;
        h ^= h >> 32;
      }
      for (; offset < size; ++offset)
        h = (h ^ bytes[offset]) * 1099511628211ULL;
      return static_cast<size_t>(h);
    }
  }

  bool operator==(const LeafBlock& o) const {
    if constexpr (LeafValueTraits<LeafType>::bytewise_equality) {
      static_assert(std::is_trivially_copyable_v<LeafType>);
      return std::memcmp(m_data.data(),o.m_data.data(),TOTAL_CELLS*sizeof(LeafType))==0;
    } else {
      for (uint32_t i = 0; i < TOTAL_CELLS; ++i)
        if (!LeafValueTraits<LeafType>::Equal(m_data[i], o.m_data[i])) return false;
      return true;
    }
  }
  bool operator!=(const LeafBlock& o) const { return !(*this == o); }

  LeafType& operator[](uint32_t flat) {
    assert(flat < TOTAL_CELLS);
    return m_data[flat];
  }
  const LeafType& operator[](uint32_t flat) const {
    assert(flat < TOTAL_CELLS);
    return m_data[flat];
  }

  template <typename... Coords>
  LeafType& Get(Coords... coords) {
    static_assert(sizeof...(Coords) == Dim, "Number of coordinates must match Dim");
    uint32_t indices[] = {static_cast<uint32_t>(coords)...};
    return m_data[FlatIndex(indices)];
  }

  template <typename... Coords>
  const LeafType& Get(Coords... coords) const {
    static_assert(sizeof...(Coords) == Dim, "Number of coordinates must match Dim");
    uint32_t indices[] = {static_cast<uint32_t>(coords)...};
    return m_data[FlatIndex(indices)];
  }

  std::array<LeafType, TOTAL_CELLS>& Data() noexcept { return m_data; }
  const std::array<LeafType, TOTAL_CELLS>& Data() const noexcept { return m_data; }

  void Fill(const LeafType& value) { m_data.fill(value); }

private:
  uint32_t FlatIndex(const uint32_t indices[]) const {
    // Last axis fastest. In 3D the index is z + Size * (y + Size * x).
    if constexpr (Dim == 2) {
      return indices[0] * Size + indices[1];
    } else {
      return (indices[0] * Size + indices[1]) * Size + indices[2];
    }
  }

  std::array<LeafType, TOTAL_CELLS> m_data;
};

}  // namespace veng

template <uint32_t S, typename L, uint32_t D, typename H>
struct std::hash<veng::LeafBlock<S, L, D, H>> {
  size_t operator()(const veng::LeafBlock<S, L, D, H>& block) const
      noexcept(noexcept(block.Hash())) {
    return block.Hash();
  }
};

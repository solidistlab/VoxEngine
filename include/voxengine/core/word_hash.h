#pragma once
#include <cstdint>
#include <initializer_list>

namespace veng {
template <class Range, class Word>
uint32_t HashSplitWords32(const Range& range, Word word) {
  uint32_t hash = 0;
  for (const auto& value : range) {
    const uint64_t bits = word(value);
    for (unsigned shift : {0u, 32u}) {
      hash ^= static_cast<uint32_t>(bits >> shift);
      hash += ~(hash << 15);
      hash ^= hash >> 10;
      hash *= 9;
      hash ^= hash >> 6;
      hash += ~(hash << 11);
      hash ^= hash >> 16;
    }
  }
  return hash;
}
}  // namespace veng

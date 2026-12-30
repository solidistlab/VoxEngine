#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#ifdef _MSC_VER
#include <intrin.h>
#endif

namespace veng {
namespace bitmap {
// Bit ranges must fit the supplied words.
template <class Words>
void SetBitRange(Words& bits, uint64_t begin, uint64_t length) {
  while (length != 0) {
    const size_t word = static_cast<size_t>(begin >> 6u);
    const uint32_t offset = static_cast<uint32_t>(begin & 63u);
    const uint32_t take =
        static_cast<uint32_t>(std::min<uint64_t>(length, 64u - offset));
    const uint64_t mask = take == 64 ? std::numeric_limits<uint64_t>::max()
                                     : ((uint64_t{1} << take) - 1u);
    bits[word] |= mask << offset;
    begin += take;
    length -= take;
  }
}
template <class Words>
bool BitRangeHasAny(const Words& bits, uint64_t begin, uint64_t length) {
  while (length != 0) {
    const size_t word = static_cast<size_t>(begin >> 6u);
    const uint32_t offset = static_cast<uint32_t>(begin & 63u);
    const uint32_t take =
        static_cast<uint32_t>(std::min<uint64_t>(length, 64u - offset));
    const uint64_t mask = take == 64 ? std::numeric_limits<uint64_t>::max()
                                     : ((uint64_t{1} << take) - 1u);
    if ((bits[word] & (mask << offset)) != 0) return true;
    begin += take;
    length -= take;
  }
  return false;
}
template <class Words>
bool BitRangeIsAll(const Words& bits, uint64_t begin, uint64_t length) {
  while (length != 0) {
    const size_t word = static_cast<size_t>(begin >> 6u);
    const uint32_t offset = static_cast<uint32_t>(begin & 63u);
    const uint32_t take =
        static_cast<uint32_t>(std::min<uint64_t>(length, 64u - offset));
    const uint64_t mask = take == 64 ? std::numeric_limits<uint64_t>::max()
                                     : ((uint64_t{1} << take) - 1u);
    if ((bits[word] & (mask << offset)) != (mask << offset)) return false;
    begin += take;
    length -= take;
  }
  return true;
}
template <class Words>
uint64_t ReadBitWindow(const Words& bits, uint64_t begin) {
  const size_t word = static_cast<size_t>(begin >> 6u);
  const uint32_t offset = static_cast<uint32_t>(begin & 63u);
  uint64_t result = bits[word] >> offset;
  if (offset != 0 && word + 1u < bits.size()) {
    result |= bits[word + 1u] << (64u - offset);
  }
  return result;
}
// Requires a nonzero word.
inline uint32_t FirstSetBit(uint64_t bits) {
#if defined(_MSC_VER)
  unsigned long index = 0;
  _BitScanForward64(&index, bits);
  return static_cast<uint32_t>(index);
#else
  return static_cast<uint32_t>(__builtin_ctzll(bits));
#endif
}
template <class Words>
uint32_t FindNextColumnBit(const Words& bits, uint64_t columnBegin,
                           uint32_t depth, uint32_t start, bool value) {
  uint32_t chunk = start & ~uint32_t{63};
  while (chunk < depth) {
    const uint32_t valid = std::min<uint32_t>(64u, depth - chunk);
    uint64_t candidates = ReadBitWindow(bits, columnBegin + chunk);
    if (!value) candidates = ~candidates;
    const uint32_t offset = start > chunk ? start - chunk : 0u;
    candidates &= std::numeric_limits<uint64_t>::max() << offset;
    if (valid < 64u) candidates &= (uint64_t{1} << valid) - 1u;
    if (candidates != 0) return chunk + FirstSetBit(candidates);
    chunk += 64u;
    start = chunk;
  }
  return depth;
}

}  // namespace bitmap
// Emits half-open runs in column order. Return true to stop.
template <class Words, class Emit>
bool VisitBitmapRuns(const Words& words, uint64_t begin, uint32_t depth,
                     bool value, Emit emit) {
  uint32_t at = 0;
  while (at < depth) {
    at = bitmap::FindNextColumnBit(words, begin, depth, at, value);
    const uint32_t first = at;
    at = bitmap::FindNextColumnBit(words, begin, depth, at, !value);
    if (first != at && emit(first, at)) return true;
  }
  return false;
}
// Inputs must be sorted and disjoint. Touching endpoints do not overlap.
template <class Index, class Begin, class End, class Join>
bool JoinSortedIntervals(Index first, Index firstEnd, Index second,
                         Index secondEnd, Begin begin, End end, Join join) {
  while (first < firstEnd && second < secondEnd) {
    if (end(first) <= begin(second))
      ++first;
    else if (end(second) <= begin(first))
      ++second;
    else {
      if (join(first, second)) return true;
      if (end(first) < end(second))
        ++first;
      else if (end(second) < end(first))
        ++second;
      else {
        ++first;
        ++second;
      }
    }
  }
  return false;
}
template <class Join>
bool VisitNegativeGridEdges2(uint64_t width, uint64_t height, Join join) {
  for (uint64_t x = 0; x < width; ++x)
    for (uint64_t y = 0; y < height; ++y) {
      const uint64_t at = x * height + y;
      if (y != 0 && join(at, at - 1)) return true;
      if (x != 0 && join(at, at - height)) return true;
    }
  return false;
}

}  // namespace veng

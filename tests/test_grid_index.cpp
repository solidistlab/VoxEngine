#include <voxengine/core/grid_index.h>

#include <cstdint>
#include <initializer_list>
#include <limits>
#include <stdexcept>

namespace {
template <class Int>
void CheckWidth(Int width) {
  constexpr Int low = (std::numeric_limits<Int>::min)();
  constexpr Int high = (std::numeric_limits<Int>::max)();
  const Int samples[] = {low, low + 1, -width, -1, 0, 1, width, high};
  for (Int x : samples) {
    const auto [block, local] = veng::SplitGridIndex(x, width);
    if (local < 0 || local >= width)
      throw std::runtime_error("local coordinate out of bounds");
    // Keep the intermediate product representable at the negative limit.
    const Int roundTrip = x < 0 ? (block + 1) * width + (local - width)
                                : block * width + local;
    if (roundTrip != x) throw std::runtime_error("grid coordinate changed");
  }
}
}  // namespace

int main() {
  static_assert(veng::AlignDown(-9, 8) == -16);
  static_assert(veng::AlignUp(-9, 8) == -8);
  static_assert(veng::BlockRange(-17, 16, 16).begin == -2);
  static_assert(veng::BlockRange(-17, 16, 16).end == 1);
  static_assert(veng::BlockRange(3, 3, 8).end == 0);
  static_assert(veng::BlockRange(-1, -1, 8).end == -1);
  constexpr auto low = (std::numeric_limits<int64_t>::min)();
  constexpr auto high = (std::numeric_limits<int64_t>::max)();
  static_assert(veng::AlignDown(low, 16) == low);
  static_assert(veng::CeilDiv(high, 2) == high / 2 + 1);
  static_assert(veng::BlockRange(low, high, 1).end == high);
  static_assert(veng::BlockRange(-1, int64_t{1} << 31, 8).end == (1 << 28));
  for (int64_t x = -256; x <= 256; ++x) {
    const auto a = veng::AlignDown(x, 16);
    const auto b = veng::AlignUp(x, 16);
    if (a > x || x - a >= 16 || b < x || b - x >= 16 ||
        a != 16 * veng::FloorDiv(x, 16) || b != 16 * veng::CeilDiv(x, 16) ||
        a % 16 != 0 || b % 16 != 0)
      throw std::runtime_error("invalid signed block boundary");
  }
  for (int width = 1; width <= 13; ++width) {
    for (int begin = -48; begin <= 48; ++begin) {
      for (int end = begin; end <= 48; ++end) {
        const auto range = veng::BlockRange(begin, end, width);
        if (begin == end) {
          if (range.begin != range.end) throw std::runtime_error("nonempty block range");
        } else if (range.begin * width > begin || (range.begin + 1) * width <= begin ||
                   range.end * width < end || (range.end - 1) * width >= end) {
          throw std::runtime_error("block range does not cover interval tightly");
        }
      }
    }
  }
  try { (void)veng::AlignDown(low, 3); return 1; } catch (const std::overflow_error&) {}
  try { (void)veng::AlignUp(high, 2); return 1; } catch (const std::overflow_error&) {}
  try { (void)veng::BlockRange(2, 1, 3); return 1; } catch (const std::invalid_argument&) {}
  try { (void)veng::BlockRange(1, 1, 0); return 1; } catch (const std::invalid_argument&) {}
  static_assert(veng::SplitGridIndex(-1, 8).block == -1);
  static_assert(veng::SplitGridIndex(-1, 8).local == 7);
  static_assert(veng::SplitGridIndex(-8, 8).local == 0);
  static_assert(veng::SplitGridIndex(-9, int64_t{8}).block == -2);
  for (int width = 1; width < 259; ++width) {
    CheckWidth<int32_t>(width);
    CheckWidth<int64_t>(width);
  }
  CheckWidth((std::numeric_limits<int64_t>::max)());
  for (int width : {0, -1}) {
    try {
      (void)veng::SplitGridIndex(1, width);
      return 1;
    } catch (const std::invalid_argument&) {
    }
  }
}

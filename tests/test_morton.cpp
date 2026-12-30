#include <voxengine/core/morton.h>

#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace {
void Check(bool ok) {
  if (!ok) throw std::runtime_error("Morton order mismatch");
}

template <class F>
void Reject(F fn) {
  try {
    fn();
  } catch (const std::out_of_range&) {
    return;
  }
  throw std::runtime_error("out-of-range Morton input accepted");
}

template <std::size_t Dim>
void CheckOrder() {
  constexpr unsigned bits = 3;
  constexpr auto count = 1u << (bits * Dim);
  for (unsigned key = 0; key < count; ++key) {
    const auto point = veng::MortonDecode<Dim, bits>(key);
    Check(veng::MortonEncode<Dim, bits>(point) == key);
    for (unsigned direction = 0; direction < (1u << Dim); ++direction) {
      std::array<bool, Dim> reverse{};
      std::array<std::int32_t, Dim> signedPoint{};
      unsigned expected = 0;
      for (std::size_t axis = 0; axis < Dim; ++axis) {
        reverse[axis] = (direction & (1u << axis)) != 0;
        signedPoint[axis] = static_cast<std::int32_t>(point[axis]) - 4;
        for (unsigned bit = 0; bit < bits; ++bit) {
          const auto digit = ((point[axis] >> bit) & 1u) ^ reverse[axis];
          expected |= digit << (bit * Dim + Dim - 1 - axis);
        }
      }
      Check(veng::DirectedMortonKey<Dim, bits>(signedPoint, reverse) == expected);
    }
  }
}
}  // namespace

int main() {
  static_assert(veng::MortonEncode<2>({1, 0}) == 2);
  static_assert(veng::MortonEncode<3>({1, 0, 1}) == 5);
  static_assert(veng::MortonDecode<3>(6)[1] == 1);
  static_assert(veng::DirectedMortonKey<2, 29>({-(1 << 28), (1 << 28) - 1}, {false, true}) == 0);
  constexpr auto low = (std::numeric_limits<std::int32_t>::min)();
  constexpr auto high = (std::numeric_limits<std::int32_t>::max)();
  Check(veng::DirectedMortonKey<2>({low, high}, {true, false}) == UINT64_MAX);
  Check(veng::MortonEncode<2>(veng::MortonDecode<2>(UINT64_MAX)) == UINT64_MAX);
  Check(veng::MortonEncode<3>(veng::MortonDecode<3>(INT64_MAX)) == INT64_MAX);
  CheckOrder<2>();
  CheckOrder<3>();
  Reject([] { veng::MortonEncode<3>({0, 1u << 21, 0}); });
  Reject([] { veng::MortonDecode<3>(UINT64_MAX); });
  Reject([] { veng::DirectedMortonKey<2, 29>({0, 1 << 28}, {}); });
  Reject([] { veng::DirectedMortonKey<2, 29>({-(1 << 28) - 1, 0}, {}); });
}

#pragma once

#include <cstdint>
#include <functional>
#include "voxengine/core/value_traits.h"

namespace veng {

/// Unsigned distance with two 16-bit parts. One fractional unit is 1/65535.
struct FixedPoint16_16 {
  uint16_t integer = 0;
  uint16_t fractional = 0;

  FixedPoint16_16() = default;
  FixedPoint16_16(uint16_t intPart, uint16_t fracPart)
      : integer(intPart), fractional(fracPart) {}

  bool operator==(const FixedPoint16_16& o) const {
    return integer == o.integer && fractional == o.fractional;
  }
  bool operator!=(const FixedPoint16_16& o) const { return !(*this == o); }

  float ToFloat() const {
    return static_cast<float>(integer) + static_cast<float>(fractional) / 65535.0f;
  }

  /// Clamp nonpositive values to zero and round the fraction to the nearest unit.
  static FixedPoint16_16 FromFloat(float dist) {
    FixedPoint16_16 r;
    if (dist <= 0.0f) {
      return r;
    }
    int whole = static_cast<int>(dist);
    r.integer = static_cast<uint16_t>(whole);
    float frac = dist - static_cast<float>(whole);
    r.fractional = static_cast<uint16_t>(frac * 65535.0f + 0.5f);
    return r;
  }

  bool IsZero() const { return integer == 0 && fractional == 0; }
};

template <> struct LeafValueTraits<FixedPoint16_16>
    : BytewiseLeafValueTraits<FixedPoint16_16> {};

}  // namespace veng

template <>
struct std::hash<veng::FixedPoint16_16> {
  size_t operator()(const veng::FixedPoint16_16& v) const noexcept {
    size_t h = std::hash<uint16_t>{}(v.integer);
    h ^= std::hash<uint16_t>{}(v.fractional) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};

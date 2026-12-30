#pragma once

#include <cstddef>
#include <functional>
#include <type_traits>

namespace veng {

/// Specialize hash and equality together. Equal values must hash alike.
template <typename Value>
struct LeafValueTraits {
  static constexpr bool bytewise_equality =
      (std::is_integral_v<Value> || std::is_enum_v<Value>) &&
      std::has_unique_object_representations_v<Value>;
  static size_t Hash(const Value& value) { return std::hash<Value>{}(value); }
  static bool Equal(const Value& a, const Value& b) { return a == b; }
};

/// Compare all bytes, including padding, signed zeros and NaN payloads.
/// Initialize every byte before hashing.
template <typename Value>
struct BytewiseLeafValueTraits {
  static_assert(std::is_trivially_copyable_v<Value>);
  static constexpr bool bytewise_equality = true;
};

}  // namespace veng

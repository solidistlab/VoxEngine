#pragma once

#include <cstddef>

namespace veng {

struct NoHeader {};

/// Derived metadata is excluded from equality and hashing.
template <typename HeaderType>
struct HeaderMixin {
  HeaderType header{};
};

template <>
struct HeaderMixin<NoHeader> {};

}  // namespace veng
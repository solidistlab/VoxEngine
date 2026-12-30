#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <vector>
#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>

#include "voxengine/math/matrix3.h"

namespace veng {

using VolumeBytes = std::vector<unsigned char>;

namespace volume_detail {

inline bool LittleEndian() {
  const uint16_t one = 1;
  return *reinterpret_cast<const unsigned char*>(&one) == 1;
}

template <class T>
void Put(VolumeBytes& bytes, T x) {
  static_assert(sizeof(T) <= 8 && std::is_arithmetic_v<T>);
  const auto offset = bytes.size();
  bytes.resize(offset + sizeof(T));
  auto* dest = bytes.data() + offset;
  std::memcpy(dest, &x, sizeof(T));
  if (!LittleEndian()) std::reverse(dest, dest + sizeof(T));
}

struct Cursor {
  const VolumeBytes& bytes;
  std::size_t pos = 0;
  template <class T>
  T Get() {
    if (bytes.size() - pos < sizeof(T)) throw std::runtime_error("truncated grid field");
    std::array<unsigned char, sizeof(T)> repr{};
    std::memcpy(repr.data(), bytes.data() + pos, sizeof(T));
    pos += sizeof(T);
    if (!LittleEndian()) std::reverse(repr.begin(), repr.end());
    T value;
    std::memcpy(&value, repr.data(), sizeof(T));
    if constexpr (std::is_floating_point_v<T>)
      if (!std::isfinite(value)) throw std::runtime_error("invalid grid scalar");
    return value;
  }
};

inline uint32_t Checksum(const VolumeBytes& bytes) {
  uint32_t hash = 2166136261u;
  for (auto byte : bytes) hash = (hash ^ byte) * 16777619u;
  return hash;
}
}  // namespace volume_detail

// Specialize for application values. Encode members in a stable order.
template <class T, class Enable = void>
struct ValueCodec;

struct ValueEncoder {
  VolumeBytes bytes;
  template <class T>
  void Put(const T& value) {
    ValueCodec<T>::Encode(*this, value);
  }
  void Blob(const VolumeBytes& value) {
    if (value.size() > UINT32_MAX) throw std::length_error("VSG1 value too large");
    volume_detail::Put(bytes, static_cast<uint32_t>(value.size()));
    bytes.insert(bytes.end(), value.begin(), value.end());
  }
};

struct ValueDecoder {
  volume_detail::Cursor cursor;
  explicit ValueDecoder(const VolumeBytes& data) : cursor{data} {}
  template <class T>
  T Get() {
    return ValueCodec<T>::Decode(*this);
  }
  std::size_t Remaining() const { return cursor.bytes.size() - cursor.pos; }
  uint32_t Count(std::size_t minBytes) {
    const auto n = cursor.Get<uint32_t>();
    if (!minBytes || n > Remaining() / minBytes) throw std::runtime_error("invalid VSG1 count");
    return n;
  }
  VolumeBytes Blob() {
    const auto n = Count(1);
    const auto begin = cursor.bytes.begin() + cursor.pos;
    cursor.pos += n;
    return {begin, begin + n};
  }
  void Finish() const {
    if (Remaining()) throw std::runtime_error("trailing VSG1 data");
  }
};

template <class T>
struct ValueCodec<T, std::enable_if_t<(std::is_integral_v<T> && sizeof(T) <= 8) ||
                                      std::is_same_v<T, float> || std::is_same_v<T, double>>> {
  static constexpr uint32_t Version = 1;
  static std::string Name() {
    if constexpr (std::is_same_v<T, bool>) return "bool";
    const char* prefix = std::is_floating_point_v<T> ? "f" : std::is_signed_v<T> ? "i" : "u";
    return prefix + std::to_string(8 * sizeof(T));
  }
  static void Encode(ValueEncoder& out, T v) {
    if constexpr (std::is_floating_point_v<T>)
      if (!std::isfinite(v)) throw std::invalid_argument("nonfinite VSG1 value");
    if constexpr (std::is_same_v<T, bool>)
      volume_detail::Put(out.bytes, uint8_t(v));
    else
      volume_detail::Put(out.bytes, v);
  }
  static T Decode(ValueDecoder& in) {
    if constexpr (std::is_same_v<T, bool>) {
      const auto v = in.cursor.Get<uint8_t>();
      if (v > 1) throw std::runtime_error("invalid VSG1 boolean");
      return v != 0;
    } else
      return in.cursor.Get<T>();
  }
};

template <>
struct ValueCodec<std::string> {
  static constexpr uint32_t Version = 1;
  static std::string Name() { return "string"; }
  static void Encode(ValueEncoder& out, const std::string& s) {
    out.Blob(VolumeBytes(s.begin(), s.end()));
  }
  static std::string Decode(ValueDecoder& in) {
    auto bytes = in.Blob();
    return std::string(bytes.begin(), bytes.end());
  }
};

template <class T, std::size_t N>
struct ValueCodec<std::array<T, N>> {
  static constexpr uint32_t Version = ValueCodec<T>::Version;
  static std::string Name() {
    return "array[" + std::to_string(N) + "]<" + ValueCodec<T>::Name() + ">";
  }
  static void Encode(ValueEncoder& out, const std::array<T, N>& v) {
    for (const auto& x : v) out.Put(x);
  }
  static std::array<T, N> Decode(ValueDecoder& in) {
    std::array<T, N> result{};
    for (auto& x : result) x = in.Get<T>();
    return result;
  }
};

template <class T>
struct ValueCodec<Matrix3<T>> {
  static constexpr uint32_t Version = ValueCodec<T>::Version;
  static std::string Name() { return "matrix3<" + ValueCodec<T>::Name() + ">"; }
  static void Encode(ValueEncoder& out, const Matrix3<T>& v) {
    for (const auto& row : v.m_data)
      for (const auto& x : row) out.Put(x);
  }
  static Matrix3<T> Decode(ValueDecoder& in) {
    Matrix3<T> result;
    for (auto& row : result.m_data)
      for (auto& x : row) x = in.Get<T>();
    return result;
  }
};

}  // namespace veng

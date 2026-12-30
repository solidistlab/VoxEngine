#pragma once

#include <cstdint>
#include <functional>

namespace veng {

/// Bit 31 marks leaves. The low 31 bits hold the index.
class NodeHandle {
public:
  static constexpr uint32_t LEAF_BIT = 0x80000000u;
  static constexpr uint32_t INVALID_VAL = 0xFFFFFFFFu;

  static NodeHandle Invalid() noexcept { return NodeHandle(INVALID_VAL); }

  static NodeHandle Leaf(uint32_t index) noexcept { return NodeHandle(LEAF_BIT | index); }

  static NodeHandle Internal(uint32_t index) noexcept { return NodeHandle(index); }

  NodeHandle() noexcept : m_raw(INVALID_VAL) {}

  /// Checks only the invalid sentinel.
  bool IsValid() const noexcept { return m_raw != INVALID_VAL; }

  bool IsLeaf() const noexcept { return m_raw != INVALID_VAL && (m_raw & LEAF_BIT) != 0; }

  bool IsInternal() const noexcept { return m_raw != INVALID_VAL && (m_raw & LEAF_BIT) == 0; }

  uint32_t GetIndex() const noexcept { return m_raw & ~LEAF_BIT; }

  uint32_t GetRaw() const noexcept { return m_raw; }

  bool operator==(const NodeHandle& other) const noexcept { return m_raw == other.m_raw; }
  bool operator!=(const NodeHandle& other) const noexcept { return m_raw != other.m_raw; }
  bool operator<(const NodeHandle& other) const noexcept { return m_raw < other.m_raw; }

private:
  explicit NodeHandle(uint32_t raw) noexcept : m_raw(raw) {}

  uint32_t m_raw;
};

}  // namespace veng

template <>
struct std::hash<veng::NodeHandle> {
  size_t operator()(const veng::NodeHandle& h) const noexcept {
    return std::hash<uint32_t>{}(h.GetRaw());
  }
};

#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace veng {

// Child index = 4*x + 2*y + z. Equal Hamming distances form one wave.
using OctantOrder = std::array<std::uint8_t, 8>;

constexpr OctantOrder MakeOctantOrder(std::uint8_t corner) {
  if (corner >= 8) throw std::invalid_argument("invalid sweep corner");
  OctantOrder order{0, 1, 2, 4, 3, 5, 6, 7};
  for (auto& child : order) child ^= corner;
  return order;
}

constexpr std::array<OctantOrder, 8> MakeOctantSweepOrders(
    const OctantOrder& corners) {
  std::array<OctantOrder, 8> orders{};
  for (std::size_t i = 0; i < corners.size(); ++i)
    orders[i] = MakeOctantOrder(corners[i]);
  return orders;
}

// Consecutive pairs start at opposite corners.
inline constexpr auto kPairedOctantSweeps =
    MakeOctantSweepOrders({7, 0, 5, 2, 6, 1, 4, 3});

template<class T>
constexpr std::array<T, 3> OctantSweepDirection(
    const OctantOrder& order, T forward, T reverse) {
  return {(order[0] & 4) ? reverse : forward,
          (order[0] & 2) ? reverse : forward,
          (order[0] & 1) ? reverse : forward};
}

struct OctantWave {
  const std::uint8_t* children;
  std::uint8_t size;
  bool last;
};

// Finish and publish each wave before returning from visit.
template<class Visit>
void ForEachOctantWave(const OctantOrder& order, Visit visit) {
  constexpr std::array<std::uint8_t, 4> sizes{1, 3, 3, 1};
  std::size_t offset = 0;
  for (auto size : sizes) {
    visit(OctantWave{order.data() + offset, size, offset + size == order.size()});
    offset += size;
  }
}

template<class Children,class Order,class Visit>
bool SweepChildrenInPlace(Children& children,const Order& order,Visit visit) {
  bool changed=false;
  for(auto child:order) {
    const auto updated=visit(child,children[child]);
    changed|=updated!=children[child];children[child]=updated;
  }
  return changed;
}

}  // namespace veng

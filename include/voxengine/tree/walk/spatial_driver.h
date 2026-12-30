#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

#include "voxengine/tree/walk/state_traversal.h"
#include "voxengine/tree/walk/state_visit.h"

namespace veng {
template <std::size_t Dim, class Scalar, class Span>
struct TreeRegion {
  std::array<Scalar, Dim> minimum{};
  Span span{};
  uint32_t depth = 0;
};
template <std::size_t Dim, class Scalar, class Span>
auto ChildTreeRegion(const TreeRegion<Dim, Scalar, Span>& parent,
                     uint32_t child) {
  auto region = parent;
  region.span = parent.span / 2;
  ++region.depth;
  for (std::size_t axis = 0; axis < Dim; ++axis)
    region.minimum[axis] +=
        static_cast<Scalar>((child >> (Dim - 1 - axis)) & 1u) *
        static_cast<Scalar>(region.span);
  return region;
}
struct NaturalSpatialChildOrder {
  uint32_t operator()(uint32_t slot) const { return slot; }
};
template <std::size_t Dim, class Handle, class Scalar, class Span, class Enter,
          class Child, class Order = NaturalSpatialChildOrder>
void VisitSpatialTreeOccurrences(Handle root,
                                 const std::array<Scalar, Dim>& minimum,
                                 Span span, Enter enter, Child child,
                                 Order order = {}) {
  using Region = TreeRegion<Dim, Scalar, Span>;
  struct State {
    Handle handle;
    Region region;
  };
  VisitTreeStates<(1u << Dim)>(
      State{root, {minimum, span, 0}},
      [&](const State& at) { return enter(at.handle, at.region); },
      [&](const State& at, bool, uint32_t slot) {
        const auto mapped = order(slot);
        return State{child(at.handle, mapped),
                     ChildTreeRegion(at.region, mapped)};
      });
}
template <class Result, std::size_t Dim, class Scalar, class Span,
          class Terminal, class Build>
Result BuildSpatialTreeRegions(const TreeRegion<Dim, Scalar, Span>& root,
                               Terminal terminal, Build build) {
  using Region = TreeRegion<Dim, Scalar, Span>;
  auto traversal = MakeTreeStateTraversal<Region, Result, (1u << Dim)>(
      [&](const Region& region) {
        TreeTraversalFrame<Result> frame;
        frame.result = terminal(region);
        return frame;
      },
      [](const Region& region, auto&, uint32_t slot) {
        return ChildTreeRegion(region, slot);
      },
      [&](const Region& region, auto&, const auto& children) {
        return build(region, children);
      });
  return traversal.Traverse(root);
}
// Requires a contained point and finite tree height.
template <std::size_t Dim, class Handle, class Scalar, class Span, class Leaf,
          class Child>
Handle LocateSpatialTreeLeaf(Handle root, const std::array<Scalar, Dim>& point,
                             TreeRegion<Dim, Scalar, Span> region, Leaf leaf,
                             Child child) {
  while (!leaf(root)) {
    const auto half = region.span / 2;
    uint32_t slot = 0;
    for (std::size_t axis = 0; axis < Dim; ++axis)
      if (point[axis] >= region.minimum[axis] + static_cast<Scalar>(half))
        slot |= 1u << (Dim - 1 - axis);
    root = child(root, slot);
    region = ChildTreeRegion(region, slot);
  }
  return root;
}
}  // namespace veng

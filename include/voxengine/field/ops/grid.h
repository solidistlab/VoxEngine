#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <queue>
#include <vector>
namespace veng {
// Positive extents, valid indices, first axis fastest.
inline std::array<std::size_t, 3> GridCoordinateXFast(
    std::size_t cell, const std::array<std::size_t, 3>& extent) {
  const auto plane = extent[0] * extent[1];
  return {cell % extent[0], (cell / extent[0]) % extent[1], cell / plane};
}
inline bool GridNeighborXFast(std::size_t cell,
                              const std::array<std::size_t, 3>& extent,
                              const std::array<int, 3>& delta,
                              std::size_t& result) {
  const auto coordinate = GridCoordinateXFast(cell, extent);
  std::array<std::size_t, 3> next{};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const auto value = static_cast<std::ptrdiff_t>(coordinate[axis]) +
                       static_cast<std::ptrdiff_t>(delta[axis]);
    if (value < 0 || value >= static_cast<std::ptrdiff_t>(extent[axis]))
      return false;
    next[axis] = static_cast<std::size_t>(value);
  }
  result = next[0] + extent[0] * (next[1] + extent[1] * next[2]);
  return true;
}
// Mark before enqueue to avoid duplicates. The caller validates seeds.
template <class Accept, class Discover, class Neighbors, class Emit>
void FloodBreadthFirst(std::size_t seed, Accept accept, Discover discover,
                       Neighbors neighbors, Emit emit) {
  std::queue<std::size_t> pending;
  pending.push(seed);
  discover(seed);
  while (!pending.empty()) {
    const auto cell = pending.front();
    pending.pop();
    emit(cell);
    neighbors(cell, [&](std::size_t other) {
      if (accept(other)) {
        discover(other);
        pending.push(other);
      }
    });
  }
}
template <class Selected, class Neighbors>
std::vector<std::vector<std::size_t>> GridComponents(std::size_t count,
                                                     Selected selected,
                                                     Neighbors neighbors) {
  std::vector<std::vector<std::size_t>> result;
  std::vector<uint8_t> visited(count, 0);
  for (std::size_t seed = 0; seed < count; ++seed) {
    if (visited[seed] || !selected(seed)) continue;
    result.emplace_back();
    FloodBreadthFirst(
        seed,
        [&](std::size_t other) { return !visited[other] && selected(other); },
        [&](std::size_t cell) { visited[cell] = 1; }, neighbors,
        [&](std::size_t cell) { result.back().push_back(cell); });
  }
  return result;
}
template <class Selected, class Neighbors>
std::vector<std::size_t> GridComponent(std::size_t count, std::size_t seed,
                                       Selected selected, Neighbors neighbors) {
  std::vector<std::size_t> result;
  std::vector<uint8_t> visited(count, 0);
  FloodBreadthFirst(
      seed,
      [&](std::size_t other) { return !visited[other] && selected(other); },
      [&](std::size_t cell) { visited[cell] = 1; }, neighbors,
      [&](std::size_t cell) { result.push_back(cell); });
  return result;
}
template <class Seed, class Active, class Neighbors>
std::vector<uint8_t> FloodAdjacentToSeeds(std::size_t count, Seed seed,
                                          Active active, Neighbors neighbors) {
  std::vector<uint8_t> reachable(count, 0);
  std::queue<std::size_t> pending;
  const auto visit = [&](std::size_t other) {
    if (active(other) && !seed(other) && !reachable[other]) {
      reachable[other] = 1;
      pending.push(other);
    }
  };
  for (std::size_t cell = 0; cell < count; ++cell) {
    if (!seed(cell)) continue;
    neighbors(cell, visit);
  }
  while (!pending.empty()) {
    const auto cell = pending.front();
    pending.pop();
    neighbors(cell, visit);
  }
  return reachable;
}
}  // namespace veng

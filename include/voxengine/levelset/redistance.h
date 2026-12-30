#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <queue>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include "voxengine/core/coord_types.h"
#include "voxengine/field/ops/sparse.h"
#include "voxengine/math/eikonal.h"

namespace veng {
namespace detail {
inline Coord3i Adjacent(Coord3i p, int axis, int side) {
  p[axis] = LatticeIndex(double(p[axis]) + side);
  return p;
}
}  // namespace detail

// Subcell interface seeds followed by a first-order, two-sided fast march.
template<class Grid>
Grid ReinitializeSdf(const Grid& input, double band, std::size_t maxVisited = 16000000) {
  using T = typename Grid::Value;
  static_assert(std::is_floating_point_v<T>);
  const double h = input.Spacing();
  if (!(input.OutsideValue() > 0 && band > 0 && band <= (std::numeric_limits<T>::max)()))
    throw std::invalid_argument("expected positive exterior and band");
  Grid out(static_cast<T>(band), h);
  if (!(out.OutsideValue() > 0)) throw std::invalid_argument("band too small");
  struct State { double distance; bool accepted; };
  struct Entry {
    double distance;
    Coord3i p;
    bool operator<(const Entry& other) const {
      return distance != other.distance ? distance > other.distance : p > other.p;
    }
  };
  std::map<Coord3i, State> states;
  std::priority_queue<Entry> queue;
  const auto offer = [&](Coord3i p, double d) {
    if (!(d < band)) return;
    auto [it, inserted] = states.try_emplace(p, State{d, false});
    if (states.size() > maxVisited) throw std::length_error("fast marching limit exceeded");
    if (!inserted && (it->second.accepted || it->second.distance <= d)) return;
    it->second.distance = d;
    queue.push({d, p});
  };
  const auto seed = [&](Coord3i p) {
    const double v = input.Sample(p);
    if (v == 0) { offer(p, 0); return; }
    double inverse = 0;
    for (int axis = 0; axis < 3; ++axis) {
      double best = 0;
      for (int side : {-1, 1}) {
        const double w = input.Sample(detail::Adjacent(p, axis, side));
        if (w == 0 || (v < 0) != (w < 0))
          best = (std::max)(best, 1 + std::abs(w / v));
      }
      inverse += best * best;
    }
    if (inverse > 0) offer(p, h / std::sqrt(inverse));
  };
  input.ForEachActive([&](Coord3i p, T v) {
    if (v < 0) out.Set(p, -out.OutsideValue());
    seed(p);
    if (v < 0) {
      for (int a = 0; a < 3; ++a)
        for (int s : {-1, 1}) {
          const auto q = detail::Adjacent(p, a, s);
          if (input.Sample(q) == input.OutsideValue()) seed(q);
        }
    }
  });
  while (!queue.empty()) {
    const auto current = queue.top();
    queue.pop();
    auto& state = states.at(current.p);
    if (state.accepted) continue;
    state.accepted = true;
    const auto v = input.Sample(current.p);
    out.Set(current.p, static_cast<T>(v < 0 ? -state.distance : state.distance));
    for (int a = 0; a < 3; ++a) {
      for (int side : {-1, 1}) {
        const auto p = detail::Adjacent(current.p, a, side);
        const auto found = states.find(p);
        if (found != states.end() && found->second.accepted) continue;
        const bool negative = input.Sample(p) < 0;
        if (v != 0 && negative != (v < 0)) continue;
        std::array<double, 3> near{};
        std::size_t count = 0;
        for (int axis = 0; axis < 3; ++axis) {
          double best = band;
          for (int s : {-1, 1}) {
            const auto q = detail::Adjacent(p, axis, s);
            const auto it = states.find(q);
            if (it == states.end() || !it->second.accepted) continue;
            const auto w = input.Sample(q);
            if (w == 0 || (w < 0) == negative)
              best = (std::min)(best, it->second.distance);
          }
          if (best < band) near[count++] = best;
        }
        if (count) offer(p, SolveIsotropicEikonal(near, count, h));
      }
    }
  }
  return out;
}

}  // namespace veng

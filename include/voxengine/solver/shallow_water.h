#pragma once
#include "voxengine/solver/cartesian.h"

namespace veng {
// Conserved height and horizontal discharge per unit width.
struct WaterColumn {
  double depth = 0, qx = 0, qy = 0;
  WaterColumn operator+(WaterColumn b) const { return {depth + b.depth, qx + b.qx, qy + b.qy}; }
  WaterColumn operator-(WaterColumn b) const { return {depth - b.depth, qx - b.qx, qy - b.qy}; }
  WaterColumn operator*(double k) const { return {depth * k, qx * k, qy * k}; }
};

// Flat bed, impermeable outer walls. A closed internal face reflects on both
// sides. One shared Rusanov flux per open face conserves the water volume.
class ShallowWater2 {
  using Q = WaterColumn;
  std::vector<Q> primitive, slope, rate, stage, next;
  static double Limit(double a, double b) {
    return a * b > 0 ? std::copysign(std::min(std::abs(a), std::abs(b)), a) : 0.;
  }
  static Q Reflect(Q p, int axis) {
    if (axis == 0)
      p.qx = -p.qx;
    else
      p.qy = -p.qy;
    return p;
  }
  static Q Flux(Q l, Q r, int axis, double gravity) {
    const double a = axis == 0 ? l.qx : l.qy, b = axis == 0 ? r.qx : r.qy;
    const double speed = std::max(std::abs(a) + std::sqrt(gravity * l.depth),
                                  std::abs(b) + std::sqrt(gravity * r.depth));
    const Q left{l.depth, l.qx * l.depth, l.qy * l.depth},
        right{r.depth, r.qx * r.depth, r.qy * r.depth};
    Q f = (left * a + right * b - (right - left) * speed) * .5;
    (axis == 0 ? f.qx : f.qy) += .25 * gravity * (l.depth * l.depth + r.depth * r.depth);
    return f;
  }
  template <class Closed>
  void Evaluate(const CartesianGrid& g, const std::vector<Q>& state, double gravity, Closed& closed) {
    rate.assign(state.size(), {});
    for (int i = 0; i < g.count; ++i) {
      const auto u = state[i];
      // At a wetting front the reciprocal can overflow even when q/h is zero.
      primitive[i] = u.depth > 0 ? Q{u.depth, u.qx / u.depth, u.qy / u.depth} : Q{};
    }
    for (int axis = 0; axis < 2; ++axis) {
      const int stride = g.Stride(axis), width = g.Size(axis);
      for (int i = 0; i < g.count; ++i) {
        const int x = (i / stride) % width;
        slope[i] = {};
        if (!x || x == width - 1 || closed(i - stride, i) || closed(i, i + stride)) continue;
        const Q a = primitive[i] - primitive[i - stride], b = primitive[i + stride] - primitive[i];
        slope[i] = Q{Limit(a.depth, b.depth), Limit(a.qx, b.qx), Limit(a.qy, b.qy)} * .5;
      }
      for (int i = 0; i < g.count; ++i) {
        const int x = (i / stride) % width;
        const auto l = primitive[i] + slope[i];
        if (!x || closed(i - stride, i))
          rate[i] = rate[i] + Flux(Reflect(primitive[i], axis), primitive[i], axis, gravity);
        if (x == width - 1 || closed(i, i + stride)) {
          rate[i] = rate[i] - Flux(l, Reflect(l, axis), axis, gravity);
        } else {
          const auto f = Flux(l, primitive[i + stride] - slope[i + stride], axis, gravity);
          rate[i] = rate[i] - f;
          rate[i + stride] = rate[i + stride] + f;
        }
      }
    }
  }
  static double Speed(const std::vector<Q>& state, double gravity) {
    double bound = 0;
    for (auto u : state) {
      const double q = std::max(std::abs(u.qx), std::abs(u.qy));
      if (!(u.depth >= 0) || !std::isfinite(u.depth) || !std::isfinite(u.qx) ||
          !std::isfinite(u.qy) || (u.depth == 0 && q != 0))
        throw std::invalid_argument("invalid water state");
      if (u.depth > 0) bound = std::max(bound, q / u.depth + std::sqrt(gravity * u.depth));
    }
    return bound;
  }

 public:
  // closed(i,j) receives adjacent cells in increasing order. Keep it fixed
  // for both SSP stages. Return the accepted step, bounded by maxDt.
  template <class Closed>
  double Advance(const CartesianGrid& g, std::vector<Q>& state, double gravity, double maxDt,
                 Closed closed, double dry = 1.e-10) {
    g.Check(state);
    if (g.nz != 1 || !(gravity > 0 && std::isfinite(gravity) && maxDt > 0 && std::isfinite(maxDt) &&
                       dry >= 0 && std::isfinite(dry)))
      throw std::invalid_argument("invalid shallow water parameters");
    const auto speed = Speed(state, gravity);
    if (speed == 0) return maxDt;
    double dt = std::min(maxDt, .18 * g.dx / speed);
    primitive.resize(state.size());
    slope.resize(state.size());
    stage.resize(state.size());
    next.resize(state.size());
    for (int attempt = 0; attempt < 16 && dt > 0; ++attempt, dt *= .5) {
      auto euler = [&](const std::vector<Q>& from, std::vector<Q>& to) {
        Evaluate(g, from, gravity, closed);
        for (int i = 0; i < g.count; ++i) {
          auto u = from[i] + rate[i] * (dt / g.dx);
          if (!(u.depth >= 0) || !std::isfinite(u.depth) || !std::isfinite(u.qx) ||
              !std::isfinite(u.qy))
            return false;
          if (u.depth <= dry) u.qx = u.qy = 0;
          to[i] = u;
        }
        return true;
      };
      if (!euler(state, stage) || Speed(stage, gravity) * dt > .24 * g.dx || !euler(stage, next))
        continue;
      for (int i = 0; i < g.count; ++i) next[i] = state[i] * .5 + next[i] * .5;
      state.swap(next);
      return dt;
    }
    throw std::runtime_error("shallow water step failed");
  }
};
}  // namespace veng

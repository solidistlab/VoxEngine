#pragma once
#include "voxengine/solver/cartesian.h"

namespace veng {
// Cell-centred scalar wave with even reflection at each box face.
// Fourth-order centred differences in space and classical RK4 in time.
class WaveEquation2 {
  std::vector<double> stageU, stageV, sumU, sumV;

 public:
  template <class Source>
  void Advance(const CartesianGrid& g, std::vector<double>& u, std::vector<double>& velocity,
               double time, double dt, double speed, Source acceleration) {
    g.Check(u);
    g.Check(velocity);
    if (g.nz != 1 || g.nx < 3 || g.ny < 3 || !(speed > 0) || !std::isfinite(time + dt) ||
        &u == &velocity)
      throw std::invalid_argument("invalid wave problem");
    CartesianGrid::CheckStep(dt, .7 * g.dx / speed);
    // Store the next displacement separately so stencil reads are simultaneous.
    stageU = u;
    stageV = velocity;
    nextU.resize(u.size());
    sumU = u;
    sumV = velocity;
    const double k = speed * speed / (12 * g.dx * g.dx);
    for (int stage = 0; stage < 4; ++stage) {
      const double t = time + (stage == 0 ? 0 : stage == 3 ? dt : dt * .5);
      const double weight = (stage == 1 || stage == 2) ? dt / 3 : dt / 6;
      const double step = stage == 2 ? dt : .5 * dt;
      for (int i = 0; i < g.count; ++i) {
        const auto second = [&](int x, int n, int s) {
          const int l = x == 0 ? i : i - s, r = x == n - 1 ? i : i + s;
          const int ll = x == 0 ? i + s : x == 1 ? i - s : i - 2 * s;
          const int rr = x == n - 1 ? i - s : x == n - 2 ? i + s : i + 2 * s;
          return 16 * (stageU[l] + stageU[r]) - 30 * stageU[i] - stageU[ll] - stageU[rr];
        };
        const double a = k * (second(i % g.nx, g.nx, 1) + second(i / g.nx, g.ny, g.nx)) +
                         acceleration(i, t, stageU[i], stageV[i]);
        sumU[i] += weight * stageV[i];
        sumV[i] += weight * a;
        if (stage != 3) {
          nextU[i] = u[i] + step * stageV[i];
          stageV[i] = velocity[i] + step * a;
        }
      }
      if (stage != 3) stageU.swap(nextU);
    }
    u.swap(sumU);
    velocity.swap(sumV);
  }

 private:
  std::vector<double> nextU;
};
}  // namespace veng

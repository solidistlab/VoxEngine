#pragma once
#include "voxengine/math/eno2.h"
#include "voxengine/solver/cartesian.h"

namespace veng {
// phi_t + speed |grad phi| = 0. Extrapolate the edge value outside the local
// domain. Keep the interface away from the outer two layers.
class EnoNormalMotion3 {
  SspRk2 rk;

 public:
  template <class Velocity>
  void Advance(const CartesianGrid& g, std::vector<double>& phi, double t, double dt, double bound,
               Velocity speed) {
    g.Check(phi);
    if (!(bound > 0)) throw std::invalid_argument("invalid speed bound");
    CartesianGrid::CheckStep(dt, .3 * g.dx / bound);
    rk.Advance(phi, t, dt, [&](const auto& v, double time, auto& rate) {
      for (int i = 0; i < g.count; ++i) {
        const double f = speed(i, time);
        if (!(std::abs(f) <= bound)) throw std::invalid_argument("exceeded speed bound");
        rate[i] = 0;
        if (f == 0) continue;
        const auto p = g.Point(i);
        double norm = 0;
        for (int a = 0; a < 3; ++a) {
          if (g.Size(a) == 1) continue;
          const int s = g.Stride(a), left = p[a], right = g.Size(a) - 1 - p[a];
          const auto d = Eno2OneSidedDerivatives(
              v[i - std::min(left, 2) * s], v[i - std::min(left, 1) * s], v[i],
              v[i + std::min(right, 1) * s], v[i + std::min(right, 2) * s]);
          const double q = std::max({0., f > 0 ? d.minus : -d.minus, f > 0 ? -d.plus : d.plus});
          norm += q * q;
        }
        rate[i] = -f * std::sqrt(norm) / g.dx;
      }
    });
  }
};
}  // namespace veng

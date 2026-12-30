#pragma once
#include "voxengine/solver/cartesian.h"

namespace veng {
// du/dt = k Laplacian P(u) + S, with insulating mask boundaries.
// Each face contributes equal and opposite increments. Return integrated source
// in cell units. The caller must also bound the explicit source stiffness.
class NonlinearDiffusion3 {
  SspRk2 rk;
  std::vector<double> potential;

 public:
  template <class Potential, class Source>
  double Advance(const CartesianGrid& g, std::vector<double>& u,
                 const std::vector<unsigned char>& active, double t, double dt, double k,
                 double maxSlope, Potential map, Source source) {
    g.Check(u);
    g.Check(active);
    if (!(k > 0 && maxSlope > 0))
      throw std::invalid_argument("invalid diffusivity or potential slope");
    CartesianGrid::CheckStep(dt, g.dx * g.dx / (6 * k * maxSlope));
    potential.resize(u.size());
    double injected = 0;
    rk.Advance(u, t, dt, [&](const auto& v, double time, auto& rate) {
      for (int i = 0; i < g.count; ++i) {
        rate[i] = 0;
        if (!active[i]) continue;
        potential[i] = map(i, v[i]);
        rate[i] = source(i, time, v[i], potential[i]);
        injected += rate[i];
      }
      const double weight = k / (g.dx * g.dx);
      for (int i = 0; i < g.count; ++i)
        if (active[i]) {
          g.Faces(i, [&](int j, int, int sign) {
            if (sign < 0 || !active[j]) return;
            const double f = weight * (potential[j] - potential[i]);
            rate[i] += f;
            rate[j] -= f;
          });
        }
    });
    return .5 * dt * injected;
  }
};

// Two fields in consecutive x-fast planes. The local law supplies a rate for
// the first field, including its Laplacian. The second obeys v_t = D Lap v + a u_t.
// Thus sum(v - a u) is conserved under the zero-flux outer boundary.
class CoupledDiffusion3 {
  SspRk2 rk;

 public:
  template <class Law>
  void Advance(const CartesianGrid& g, std::vector<double>& uv, double t, double dt,
               double diffusivity, double coupling, Law law) {
    if (uv.size() != 2 * std::size_t(g.count) || !(diffusivity > 0) || !std::isfinite(coupling))
      throw std::invalid_argument("invalid coupled fields");
    CartesianGrid::CheckStep(dt, g.dx * g.dx / (6 * diffusivity));
    rk.Advance(uv, t, dt, [&](const auto& state, double time, auto& rate) {
      const double *u = state.data(), *v = u + g.count;
      double *du = rate.data(), *dv = du + g.count;
      const double h2 = g.dx * g.dx;
      for (int i = 0; i < g.count; ++i) {
        const auto p = g.Point(i);
        double lu = 0, lv = 0;
        std::array<double, 3> grad{};
        for (int a = 0; a < 3; ++a) {
          const int s = g.Stride(a);
          const int left = p[a] ? i - s : i, right = p[a] + 1 < g.Size(a) ? i + s : i;
          grad[a] = .5 * (u[right] - u[left]) / g.dx;
          lu += (u[left] - u[i]) + (u[right] - u[i]);
          lv += (v[left] - v[i]) + (v[right] - v[i]);
        }
        du[i] = law(i, time, u[i], v[i], grad, lu / h2);
        dv[i] = diffusivity * lv / h2 + coupling * du[i];
      }
    });
  }
};
}  // namespace veng

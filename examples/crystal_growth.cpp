#include "simulation_surface.h"
#include <voxengine/solver/reaction_diffusion.h>

namespace {
using namespace lab;
struct Crystal : Experiment {
  // Solve one octant with reflecting faces through the seed center.
  Grid g{41, 41, 41};
  Grid display{2 * g.nx, 2 * g.ny, 2 * g.nz};
  Field uv = Field(2 * g.count);
  veng::CoupledDiffusion3 kinetics;
  static constexpr double dt = .14, coupling = -1.85;
  double volume = 0, initial = 0, budget = 0, drift = 0, radius = 0, minimum = 0;
  Crystal()
      : Experiment("CRYSTAL GROWTH", "PHASE RK2", "ANISOTROPY", {{40.5, 40.5, 40.5}, 74, -32, 29},
                   464, 4) {
    for (int i = 0; i < g.count; ++i) {
      const auto p = g.Point(i);
      const double x = p[0] + .5, y = p[1] + .5, z = p[2] + .5, r = std::sqrt(x * x + y * y + z * z);
      uv[i] = r > 8 ? 0 : 1 / (1 + std::exp((r - 4.5) * 1.5));
      uv[g.count + i] = .64 * (1 - uv[i]) + .006 * std::cos(x) * std::cos(y) * std::cos(z);
    }
    budget = Balance();
    Measure();
    initial = volume;
  }
  double Balance() const {
    const auto mid = uv.begin() + g.count;
    return std::accumulate(mid, uv.end(), 0.) - coupling * std::accumulate(uv.begin(), mid, 0.);
  }
  void Measure() {
    volume = 0;
    radius = 0;
    minimum = 1;
    for (int i = 0; i < g.count; ++i) {
      const double p = uv[i];
      volume += 8 * p;
      minimum = std::min(minimum, uv[g.count + i]);
      if (p > .5) {
        const auto c = g.Point(i);
        radius = std::max(radius, std::sqrt(Sq(c[0] + .5) + Sq(c[1] + .5) + Sq(c[2] + .5)));
      }
    }
    drift = std::abs(Balance() - budget) / budget;
    if (step == 0 || (step + 1) % batch == 0) Record(history, radius);
  }
  void Step() {
    kinetics.Advance(g, uv, time, dt, 1., coupling,
                     [&](int, double, double p, double u, P grad, double lap) {
                       const double x = Sq(grad[0]), y = Sq(grad[1]), z = Sq(grad[2]);
                       const double cubic = (x * x + y * y + z * z) / (Sq(x + y + z) + 1.e-23);
                       const double mobility = alt ? .22 : .09 + 1.42 * Sq(Sq(cubic));
                       return mobility * (.31 * lap + 2 * p * (1 - p) * (p - .5 + 1.65 * u));
                     });
    time += dt;
    Measure();
  }
  int Octant(int i) const {
    auto p = display.Point(i);
    for (int& x : p) x = x < g.nx ? g.nx - 1 - x : x - g.nx;
    return g.Index(p[0], p[1], p[2]);
  }
  void Draw() const {
    Field phi(display.count);
    for (int i = 0; i < display.count; ++i) phi[i] = .5 - uv[Octant(i)];
    Surface(display, phi, 0, .499, [&](int i, P p) {
      const double r = std::sqrt(Sq(p[0] - 40.5) + Sq(p[1] - 40.5) + Sq(p[2] - 40.5));
      const auto tint = Mix({.08, .32, .95}, {.09, .99, .76}, r / 26);
      return Mix(tint, {.91, .98, 1.}, .12 + .5 * uv[Octant(i) + g.count]);
    });
  }
  void Info() const {
    Panel::Row(192, "RADIUS", Display(radius, 2), Panel::Accent);
    Panel::Row(222, "SOLID", Display(volume, 1));
    Panel::Row(252, "MIN DRIVE", Display(minimum, 3));
    Panel::Row(282, "BALANCE", Display(drift, 1, true));
    Panel::Row(312, "DT", Display(dt, 3));
    Panel::Row(342, "GRID", "82 X 82 X 82");
    Plot("TIP RADIUS / CELLS", 43, alt ? "ISOTROPIC" : "CUBIC");
  }
  void Check() {
    Crystal iso;
    iso.alt = true;
    Advance(iso, 80);
    Advance(*this, 80);
    Require(std::abs(iso.volume - volume) > 1., "kinetic anisotropy");
    double worst = 0;
    while (step < end) {
      Advance(*this, 1);
      worst = std::max(worst, drift);
      for (int i = 0; i < g.count; ++i)
        Require(uv[i] >= -1.e-6 && uv[i] <= 1.000001 && std::isfinite(uv[i + g.count]),
                "phase bounds");
    }
    // The principal arms should grow farther than the body diagonal.
    double axis = 0, diagonal = 0;
    for (int k = 0; k < g.nx; ++k) {
      if (uv[g.Index(k, 0, 0)] > .5) axis = k + .5;
      if (uv[g.Index(k, k, k)] > .5) diagonal = (k + .5) * std::sqrt(3.);
    }
    std::cout << "axis " << axis << " diagonal " << diagonal << std::endl;
    Require(axis > 1.5 * diagonal, "no dendrite anisotropy");
    std::cout << "seed " << initial << " solid " << volume << " radius " << radius << " balance "
              << worst << std::endl;
    Require(volume > 3 * initial && radius > 10 && radius < 41 && worst < 1.e-10,
            "growth and balance");
  }
};
}  // namespace
int main(int argc, char** argv) {
  return lab::Run<Crystal>(argc, argv);
}

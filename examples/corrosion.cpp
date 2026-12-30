#include "simulation_surface.h"
#include <voxengine/solver/normal_motion.h>

namespace {
using namespace lab;
struct Corrosion : Experiment {
  Grid g{94, 94, 25};
  Field phi = Field(g.count), speed = Field(g.count);
  veng::EnoNormalMotion3 solver;
  int initial = 0, solid = 0;
  static constexpr double dt = .085;
  Corrosion()
      : Experiment("PITTING", "ENO2 + RK2", "PASSIVATE", {{46.5, 46.5, 12}, 106, -22, 49}, 156, 1) {
    for (int i = 0; i < g.count; ++i) {
      auto p = g.Point(i);
      const double x = p[0] - 46.5, y = p[1] - 46.5, z = p[2] - 12.;
      const double r = std::hypot(x, y), a = std::atan2(y, x);
      const double gear = 37 + 5 * Clamp(.5 + 1.25 * std::cos(18 * a));
      const double web = 3.2 + 2.4 * Clamp((r - 29) / 3) + 4.2 * Clamp((17 - r) / 3);
      const double outer = std::max(std::abs(z) - web, r - gear);
      const double angle = std::remainder(a, 2 * Pi / 8);
      const double bore = 5.7 - std::hypot(r * std::cos(angle) - 24, r * std::sin(angle));
      phi[i] = std::max({outer, 8.25 - r, bore});
      initial += phi[i] < 0;
      // Fixed spatial susceptibility. Pits cut through the web and teeth.
      const double m = std::sin(.42 * x + .28 * y) * std::cos(.44 * y - .12 * x) *
                       std::sin(.16 * z + .17 * y + 1.5);
      const double attack = std::exp(-Sq((x - 21) / 16) - Sq((y + 14) / 22));
      speed[i] =
          std::min(1., .075 + .25 * Sq(m + .55) + attack * (.41 + .24 * std::cos(.68 * x - .16 * y)));
    }
    solid = initial;
    history = {100};
  }
  void Step() {
    solver.Advance(g, phi, time, dt, 1.,
                   [&](int i, double) { return alt && g.Point(i)[0] >= 47 ? 0. : -speed[i]; });
    time += dt;
    solid = 0;
    for (int i = 0; i < g.count; ++i) {
      solid += phi[i] < 0;
    }
    Record(history, 100. * solid / initial);
  }
  void Draw() const {
    Floor(g.nx, g.ny, 2);
    Surface(g, phi, 0, 4, [&](int i, P p) {
      const double wear = speed[i] * time;
      if (alt && p[0] > 46.5) return P{.24, .77, .74};
      return Mix({.76, .85, .92}, {.94, .32, .075}, (wear - .4) / 3);
    });
  }
  void Info() const {
    Panel::Row(192, "REMAINING", Display(100. * solid / initial, 2) + "%", Panel::Accent);
    Panel::Row(222, "SOLID CELLS", std::to_string(solid));
    Panel::Row(252, "REMOVED", std::to_string(initial - solid));
    Panel::Row(282, "CFL LIMIT", Display(.3, 2));
    Panel::Row(312, "DT", Display(dt, 3));
    Panel::Row(342, "TEETH", "18");
    Plot("METAL VOLUME / %", 100, alt ? "HALF SHIELD" : "EXPOSED");
  }
  void Check() {
    Corrosion protectedGear;
    protectedGear.alt = true;
    Advance(protectedGear, 20);
    Advance(*this, 20);
    Require(protectedGear.solid > solid, "shield");
    while (step < end) {
      const int before = solid;
      Advance(*this, 1);
      Require(solid <= before, "corrosion created solid");
    }
    int through = 0;
    for (int y = 0; y < g.ny; ++y)
      for (int x = 0; x < g.nx; ++x) {
        bool empty = true;
        for (int z = 0; z < g.nz; ++z) {
          const double v = phi[g.Index(x, y, z)];
          Require(std::isfinite(v), "nonfinite level set");
          empty &= v >= 0;
        }
        through += empty && protectedGear.phi[g.Index(x, y, 12)] < 0 && x >= 47;
      }
    std::cout << "volume " << initial << " -> " << solid << " newly open columns " << through
              << std::endl;
    Require(solid > 0 && solid < .8 * initial && through > 10, "expected perforation");
  }
};
}  // namespace
int main(int argc, char** argv) {
  return lab::Run<Corrosion>(argc, argv);
}

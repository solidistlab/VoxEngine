#include "simulation_surface.h"
#include <voxengine/solver/reaction_diffusion.h>

namespace {
using namespace lab;
bool Castle(double x, double y, double z) {
  if (z < 0) return false;
  x = std::abs(x);
  y = std::abs(y);
  const double r = std::hypot(x - 22, y - 16);
  if (z < 3 && x < 29 && y < 23) return true;
  if (r < 6.4 && z < 30) return true;
  if (r < 7.6 && z >= 27 && z < 33) return true;
  if (r < (49 - z) * .46 && z >= 33) return true;
  if (x < 22 && y < 18 && (x > 20 || y > 14)) {
    if (x < 4.8 && (z < 11 || Sq(x) + Sq(z - 11) < 23)) return false;
    return z < 17 || (z < 21 && std::fmod(x + y, 6.) < 3.);
  }
  const double d = std::max(x, y);
  if (d < 10 && z < 30) return true;
  if (d < 11 && z >= 27 && z < 32) return true;
  if (d < (40 - z) * 1.45 && z >= 32) return true;
  if (std::hypot(x, y) < 5 && z < 46) return true;
  return z >= 44 && std::hypot(x, y) < .36 * (62 - z);
}
struct Ice : Experiment {
  Grid g{66, 54, 66};
  Field h = Field(g.count), surface = Field(g.count, .5), transfer = Field(g.count);
  std::vector<unsigned char> active = std::vector<unsigned char>(g.count);
  veng::NonlinearDiffusion3 heat;
  static constexpr double latent = 1.5, dt = .12;
  double initial = 0, input = 0, remaining = 0, rate = 0, drift = 0, peak = 0;
  Ice()
      : Experiment("ICE CASTLE", "ENTHALPY RK2", "BASE HEATER", {{32.5, 26.5, 26}, 91, -28, 25}, 720,
                   4) {
    for (int i = 0; i < g.count; ++i) {
      const auto p = g.Point(i);
      if (Castle(p[0] - 32.5, p[1] - 26.5, p[2] - 1)) {
        active[i] = 1;
        h[i] = -.28;
        surface[i] = -.5;
        ++initial;
      }
    }
    for (int i = 0; i < g.count; ++i)
      if (active[i])
        g.Faces(i, [&](int j, int, int) {
          if (!active[j]) transfer[i] += .115;
        });
    peak = -.28;
    remaining = initial;
    history = {100.};
  }
  static double Temperature(double energy) {
    return std::min(energy, 0.) + std::max(0., energy - latent);
  }
  void Step() {
    input += heat.Advance(
        g, h, active, time, dt, .76, 1, [](int, double e) { return Temperature(e); },
        [&](int i, double, double, double t) {
          const bool floor = i < 2 * g.nx * g.ny;
          return transfer[i] * (.78 - t) + (!alt && floor ? .62 * (1.5 - t) : 0.);
        });
    time += dt;
    const double old = remaining;
    remaining = 0;
    peak = -.28;
    for (int i = 0; i < g.count; ++i)
      if (active[i]) {
        peak = std::max(peak, Temperature(h[i]));
        surface[i] = Clamp(h[i] / latent) - .5;
        remaining += .5 - surface[i];
      }
    rate = (old - remaining) / dt;
    drift = std::abs(Sum(h) + .28 * initial - input) / std::max(1., input);
    if ((step + 1) % batch == 0) Record(history, 100 * remaining / initial);
  }
  void Draw() const {
    Floor(g.nx, g.ny, .25);
    Box({2, 2, .26}, {63, 51, .48}, alt ? P{.16, .3, .42} : P{.98, .38, .12});
    Surface(g, surface, 0, .5, [&](int i, P p) {
      const auto ice = Mix({.04, .49, .78}, {.66, .95, 1.}, .28 + .72 * p[2] / 56);
      return Mix(ice, {1., .73, .29}, active[i] ? Clamp((h[i] - .18) / 1.2) : 0.);
    });
  }
  void Info() const {
    Panel::Row(192, "SOLID", Display(100 * remaining / initial, 2) + "%", Panel::Accent);
    Panel::Row(222, "MELT RATE", Display(rate));
    Panel::Row(252, "PEAK TEMP", Display(peak, 3));
    Panel::Row(282, "ENERGY ERR", Display(drift, 1, true));
    Panel::Row(312, "LATENT HEAT", Display(latent, 2));
    Panel::Row(342, "DT", Display(dt, 3));
    Plot("SOLID VOLUME / %", 100, alt ? "AIR ONLY" : "PLATE + AIR");
  }
  void Check() {
    Require(Temperature(.6) == 0 && Temperature(2.) == .5 && Temperature(-.4) == -.4, "phase law");
    // One insulated cell with constant power crosses both ends of the plateau.
    const Grid cell(1, 1, 1);
    Field state{-.25};
    for (int n = 0; n < 200; ++n) {
      heat.Advance(
          cell, state, {1}, n * .01, .01, .76, 1, [](int, double e) { return Temperature(e); },
          [](int, double, double, double) { return 1.; });
      const double exact = n < 24 ? -.25 + (n + 1) * .01 : n < 175 ? 0. : (n + 1) * .01 - 1.75;
      Require(std::abs(Temperature(state[0]) - exact) < 1.e-12, "latent heat plateau");
    }
    Ice cold;
    cold.alt = true;
    Advance(cold, 35);
    Advance(*this, 35);
    Require(remaining < cold.remaining && remaining > 0, "base flux");
    double worst = 0;
    while (step < end) {
      Advance(*this, 1);
      worst = std::max(worst, drift);
      Require(std::isfinite(remaining) && rate >= -1.e-7, "nonphysical melt");
    }
    std::cout << "initial " << initial << " solid left " << remaining << " max energy drift " << worst
              << std::endl;
    Require(worst < 1.e-9 && remaining < .5 * initial, "heat budget");
  }
};
}  // namespace
int main(int argc, char** argv) {
  return lab::Run<Ice>(argc, argv);
}

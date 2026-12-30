#include "simulation.h"
#include <voxengine/solver/wave_equation.h>

namespace {
using namespace lab;
struct Ripples : Experiment {
  Grid g{156, 126, 1};
  Field u = Field(g.count), v = Field(g.count), a = Field(g.count), b = Field(g.count);
  veng::WaveEquation2 wave;
  static constexpr double dt = .42, period = 18;
  double peak = 0, power = 0;
  Ripples()
      : Experiment("INTERFERENCE", "FD4 + RK4", "FLIP PHASE", {{77.5, 62.5, 0}, 181, -18, 52}, 570,
                   2) {
    for (int i = 0; i < g.count; ++i) {
      auto p = g.Point(i);
      a[i] = std::exp(-(Sq(p[0] - 51.) + Sq(p[1] - 62.5)) / 5);
      b[i] = std::exp(-(Sq(p[0] - 104.) + Sq(p[1] - 62.5)) / 5);
    }
  }
  void Step() {
    const double sign = alt ? -1. : 1.;
    wave.Advance(g, u, v, time, dt, 1, [&](int i, double t, double, double velocity) {
      const double omega = 2 * Pi / period;
      return .41 * std::sin(omega * t) * Clamp(t / period) * (a[i] + sign * b[i]) - .003 * velocity;
    });
    time += dt;
    peak = power = 0;
    for (double value : u) {
      peak = std::max(peak, std::abs(value));
      power += value * value;
    }
    power = std::sqrt(power / g.count);
    if ((step + 1) % batch == 0) Record(history, power);
  }
  void Draw() const {
    Floor(g.nx, g.ny, -11);
    for (int y = 0; y < g.ny - 1; ++y) {
      glBegin(GL_TRIANGLE_STRIP);
      for (int x = 0; x < g.nx; ++x)
        for (int row : {y + 1, y}) {
          const int i = g.Index(x, row);
          const double value = u[i];
          const double dx = u[g.Index(std::min(x + 1, g.nx - 1), row)] - value;
          const double dy = u[g.Index(x, std::min(row + 1, g.ny - 1))] - value;
          const double light = .77 + .37 * std::clamp(dx * 2 - dy * 1.5, -1., 1.);
          const P blue = Mix({.025, .13, .4}, {.02, .67, .82}, .78 + .85 * value);
          Color(Mix(blue, {.89, 1., .95}, value * .95), light);
          Vertex({double(x), double(row), 3.6 * value});
        }
      glEnd();
    }
    for (double x : {51., 104.}) {
      Box({x - .6, 61.9, -6}, {x + .6, 63.1, 8}, {1., .54, .17});
      Box({x - 1.25, 61.25, 8}, {x + 1.25, 63.75, 10}, {1., .89, .43});
    }
  }
  void Info() const {
    Panel::Row(192, "PEAK", Display(peak, 4), Panel::Accent);
    Panel::Row(222, "RMS", Display(power, 4));
    Panel::Row(252, "PHASE", alt ? "180 DEG" : "0 DEG");
    Panel::Row(282, "COURANT", Display(dt, 2));
    Panel::Row(312, "WAVELENGTH", "18 CELLS");
    Panel::Row(342, "GRID", "156 X 126");
    Plot("RMS DISPLACEMENT", 1., alt ? "OPPOSED" : "IN PHASE");
  }
  void Check() {
    auto symmetry = [&](double sign) {
      double err = 0;
      for (int i = 0; i < g.count; ++i) {
        const auto p = g.Point(i);
        err = std::max(err, std::abs(u[i] - sign * u[g.Index(g.nx - 1 - p[0], p[1])]));
      }
      return err;
    };
    alt = true;
    Advance(*this, 150);
    Require(symmetry(-1) < 1.e-10 && power > .01, "antisymmetric wave");
    Ripples equal;
    Advance(equal, equal.end);
    double err = 0;
    for (int i = 0; i < g.count; ++i)
      err = std::max(err, std::abs(equal.u[i] - equal.u[g.Index(g.nx - 1 - i % g.nx, i / g.nx)]));
    Require(err < 1.e-10 && equal.power > .1 && std::isfinite(equal.power), "in-phase response");
    alt = false;
    Advance(*this, end);
    Require(std::isfinite(power) && power > .01, "phase switch");
    std::cout << "in-phase symmetry " << err << " RMS " << power << std::endl;
  }
};
}  // namespace
int main(int argc, char** argv) {
  return lab::Run<Ripples>(argc, argv);
}

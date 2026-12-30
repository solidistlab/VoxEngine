#include "simulation.h"
#include <voxengine/solver/poisson.h>

namespace {
using namespace lab;
struct Electrodes : Experiment {
  Grid g{49, 39, 17};
  static constexpr int cx = 24, cy = 19, cz = 8, radius = 4;
  Field v;
  int arm = 0, offset = 0, iterations = 0;
  double error = 0, peak = 0;
  Electrodes()
      : Experiment("ELECTRIC FIELD", "MG PCG", "REVERSE", {{cx, cy, cz}, 56, -12, 67}, 90, 1) {
    Solve(0);
  }
  void Solve(int k) {
    arm = int(std::lround(12 + 4 * std::cos(2 * Pi * k / 60)));
    offset = int(std::lround(9 * std::sin(2 * Pi * k / 60)));
    Field voltage(g.count), source(g.count);
    std::vector<unsigned char> fixed(g.count);
    for (int i = 0; i < g.count; ++i) {
      const auto p = g.Point(i);
      for (int sign : {-1, 1})
        if (Sq(p[0] - cx - sign * arm) + Sq(p[1] - cy - sign * offset) + Sq(p[2] - cz) <=
            Sq(radius)) {
          fixed[i] = 1;
          voltage[i] = alt ? sign : -sign;
        }
    }
    auto result = veng::SolvePoisson3(g, fixed, voltage, source, 180, 1.e-10);
    Require(result.status == veng::PcgStatus::Converged, "field did not converge");
    error = result.relativeResidual;
    iterations = result.iterations;
    v = std::move(result.solution);
    peak = 0;
    for (int i = 0; i < g.count; ++i) {
      if (fixed[i]) continue;
      const auto p = g.Point(i);
      double n2 = 0;
      for (int axis = 0; axis < 3; ++axis) {
        const int left = p[axis] ? i - g.Stride(axis) : i;
        const int right = p[axis] + 1 < g.Size(axis) ? i + g.Stride(axis) : i;
        n2 += Sq(.5 * (v[right] - v[left]));
      }
      peak = std::max(peak, std::sqrt(n2));
    }
    Record(history, peak);
  }
  void Step() {
    Solve(step + 1);
    time += 1. / 12;
  }
  double Sample(double x, double y) const {
    x = std::clamp(x, 0., double(g.nx - 1));
    y = std::clamp(y, 0., double(g.ny - 1));
    const int ix = std::min(int(x), g.nx - 2), iy = std::min(int(y), g.ny - 2);
    const auto row = [&](int j) {
      return (1 - x + ix) * v[g.Index(ix, j, cz)] + (x - ix) * v[g.Index(ix + 1, j, cz)];
    };
    return (1 - y + iy) * row(iy) + (y - iy) * row(iy + 1);
  }
  // Midpoint integration of the normalized in-plane electric field.
  P Direction(double x, double y) const {
    const double a = Sample(x - .5, y) - Sample(x + .5, y), b = Sample(x, y - .5) - Sample(x, y + .5);
    const double s = .24 / std::max(1.e-10, std::hypot(a, b));
    return {a * s, b * s, 0};
  }
  void Draw() const {
    Box({-.2, -.2, cz - .7}, {48.2, 38.2, cz - .03}, {.17, .27, .34});
    for (int j = 0; j < 152; ++j) {
      glBegin(GL_TRIANGLE_STRIP);
      for (int i = 0; i <= 192; ++i)
        for (int k : {j, j + 1}) {
          const double x = i * .25, y = k * .25, u = Sample(x, y);
          const auto c = Mix({.035, .12, .21}, u > 0 ? P{.96, .23, .09} : P{.05, .5, .97},
                             std::sqrt(std::abs(u)));
          Color(c, 1 + .35 * std::pow(std::abs(std::cos(10 * Pi * u)), 40));
          Vertex({x, y, cz});
        }
      glEnd();
    }
    Color({.92, .94, .84});
    const int sign = alt ? 1 : -1;
    for (int i = 0; i < 26; ++i) {
      double x = cx + sign * arm + 4.1 * std::cos(i * 2 * Pi / 26),
             y = cy + sign * offset + 4.1 * std::sin(i * 2 * Pi / 26);
      glBegin(GL_LINE_STRIP);
      for (int j = 0; j < 400 && x > 0 && x < 48 && y > 0 && y < 38; ++j) {
        Vertex({x, y, cz + .05});
        if (Sq(x - cx + sign * arm) + Sq(y - cy + sign * offset) < 16) break;
        const auto q = Direction(x, y), d = Direction(x + .5 * q[0], y + .5 * q[1]);
        x += d[0];
        y += d[1];
      }
      glEnd();
    }
    for (int s : {-1, 1}) {
      for (int j = 0; j < 16; ++j) {
        glBegin(GL_TRIANGLE_STRIP);
        for (int i = 0; i <= 64; ++i)
          for (int k : {j, j + 1}) {
            const double a = i * 2 * Pi / 64, b = k * Pi / 32;
            const double x = std::cos(a) * std::cos(b), y = std::sin(a) * std::cos(b),
                         z = std::sin(b);
            const double light = .55 + .52 * std::max(0., .81 * z - .52 * x - .26 * y);
            Color(Mix(s == sign ? P{1., .41, .13} : P{.12, .75, 1.}, {1., 1., 1.},
                      std::pow(std::max(0., .904 * z - .31 * x - .29 * y), 44)),
                  light);
            Vertex({cx + s * arm + radius * x, cy + s * offset + radius * y, cz + radius * z});
          }
        glEnd();
      }
    }
  }
  void Info() const {
    Panel::Row(192, "MAX FIELD", Display(peak, 4), Panel::Accent);
    Panel::Row(222, "RESIDUAL", Display(error, 2, true));
    Panel::Row(252, "ITERATIONS", std::to_string(iterations));
    Panel::Row(282, "GAP", Display(2 * std::hypot(arm, offset) - 8, 2));
    Panel::Row(312, "POTENTIAL", "-1 / +1");
    Panel::Row(342, "DOMAIN", "49 X 39 X 17");
    Plot("PEAK FIELD", .55, alt ? "REVERSED" : "MOVING");
  }
  void Check() {
    const auto start = v;
    const double far = peak;
    alt = true;
    Solve(0);
    for (int i = 0; i < g.count; ++i) Require(std::abs(start[i] + v[i]) < 1.e-11, "polarity");
    alt = false;
    double worst = 0;
    for (int k = 0; k < end; ++k) {
      Advance(*this, 1);
      worst = std::max(worst, error);
      for (int i = 0; i < g.count; ++i)
        Require(std::abs(v[i]) <= 1.0000001 && std::abs(v[i] + v[g.count - 1 - i]) < 1.e-8,
                "field symmetry");
      if (step == 30) Require(peak > far, "gap dependence");
    }
    std::cout << "worst recomputed residual " << worst << std::endl;
    Require(worst < 1.e-10, "residual");
  }
};
}  // namespace
int main(int argc, char** argv) {
  return lab::Run<Electrodes>(argc, argv);
}

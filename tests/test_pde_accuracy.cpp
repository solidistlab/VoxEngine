#include <voxengine/solver/normal_motion.h>
#include <voxengine/solver/poisson.h>
#include <voxengine/solver/reaction_diffusion.h>
#include <voxengine/solver/shallow_water.h>
#include <voxengine/solver/wave_equation.h>
#include <iostream>
#include <numeric>

namespace {
using namespace veng;
constexpr double pi = 3.14159265358979323846;
void Check(bool ok) {
  if (!ok) throw std::runtime_error("accuracy check failed");
}
template <class F>
void Reject(F f) {
  try {
    f();
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("invalid input accepted");
}
double Wave(int n) {
  CartesianGrid g(n, n, 1, 1. / n);
  std::vector<double> u(g.count), v(g.count);
  for (int i = 0; i < g.count; ++i)
    u[i] = std::cos(2 * pi * (i % n + .5) / n) * std::cos(pi * (i / n + .5) / n);
  auto initial = u;
  WaveEquation2 eq;
  for (int i = 0; i < n; ++i)
    eq.Advance(g, u, v, i * .32 / n, .32 / n, 1, [](int, double, double, double) { return 0.; });
  double e = 0;
  for (int i = 0; i < g.count; ++i)
    e = std::max(e, std::abs(u[i] - initial[i] * std::cos(std::sqrt(5.) * pi * .32)));
  return e;
}
double Diffusion(int n) {
  CartesianGrid g(n, n, 1, 1. / n);
  std::vector<double> u(g.count);
  std::vector<unsigned char> mask(g.count, 1);
  for (int i = 0; i < g.count; ++i)
    u[i] = std::cos(pi * (i % n + .5) / n) * std::cos(pi * (i / n + .5) / n);
  auto initial = u;
  NonlinearDiffusion3 op;
  const int steps = n * n / 4;
  for (int j = 0; j < steps; ++j)
    op.Advance(
        g, u, mask, j * .025 / steps, .025 / steps, 1, 1, [](int, double a) { return a; },
        [](int, double, double, double) { return 0.; });
  double e = 0;
  for (int i = 0; i < g.count; ++i)
    e = std::max(e, std::abs(u[i] - initial[i] * std::exp(-.05 * pi * pi)));
  return e;
}
double Poisson(int n) {
  CartesianGrid g(n + 1, n + 1, n + 1, 1. / n);
  std::vector<double> u(g.count), f(g.count);
  std::vector<unsigned char> fixed(g.count);
  for (int i = 0; i < g.count; ++i) {
    const auto p = g.Point(i);
    u[i] = 1;
    for (int a : p) {
      if (!a || a == n) fixed[i] = 1;
      u[i] *= std::sin(pi * a / n);
    }
    f[i] = 3 * pi * pi * u[i];
  }
  const auto result = SolvePoisson3(g, fixed, u, f, 200, 1.e-11);
  Check(result.status == PcgStatus::Converged && result.relativeResidual < 1.e-11);
  double e = 0;
  for (int i = 0; i < g.count; ++i) e = std::max(e, std::abs(result.solution[i] - u[i]));
  return e;
}
double Sphere(int n) {
  CartesianGrid g(n, n, n, 2. / n);
  std::vector<double> phi(g.count), radius(g.count);
  for (int i = 0; i < g.count; ++i) {
    double r2 = 0;
    for (int a : g.Point(i)) {
      const double x = (a + .5) * g.dx - 1;
      r2 += x * x;
    }
    radius[i] = std::sqrt(r2);
    phi[i] = radius[i] - .6;
  }
  EnoNormalMotion3 motion;
  const int steps = n / 4;
  for (int i = 0; i < steps; ++i)
    motion.Advance(g, phi, i * .1 / steps, .1 / steps, 1, [](int, double) { return -1.; });
  double sum = 0;
  int cells = 0;
  for (int i = 0; i < g.count; ++i)
    if (std::abs(radius[i] - .5) < .08) {
      const double d = phi[i] - (radius[i] - .5);
      sum += d * d;
      ++cells;
    }
  return std::sqrt(sum / cells);
}
void Rate(const char* name, double (*error)(int), int n, double minimum) {
  const double a = error(n), b = error(2 * n), p = std::log2(a / b);
  std::cout << name << " n=" << n << " error " << a << " -> " << b << " order " << p << std::endl;
  Check(std::isfinite(p) && p > minimum);
}
// Small-amplitude standing mode. Nonlinear corrections are O(amplitude^2).
double SurfaceWave(int n) {
  CartesianGrid g(n, 3, 1, 1. / n);
  const double amplitude = 1.e-6;
  std::vector<WaterColumn> u(g.count);
  for (int i = 0; i < g.count; ++i) u[i].depth = 1 + amplitude * std::cos(2 * pi * (i % n + .5) / n);
  ShallowWater2 solver;
  double time = 0;
  while (time < .22 - 1.e-14)
    time += solver.Advance(g, u, 1, .22 - time, [](int, int) { return false; });
  double e = 0;
  for (int i = 0; i < n; ++i)
    e += std::abs((u[i].depth - 1) / amplitude -
                  std::cos(2 * pi * (i + .5) / n) * std::cos(2 * pi * time));
  return e / n;
}
double CoupledMode(int n) {
  // u_t = D Lap(u) - u, v_t = D Lap(v) - u_t, initially v = -u.
  // For eigenvalue -pi^2 and rate a=1+D*pi^2:
  // v = ((a-1) exp(t) - a) exp(-a*t) times the initial spatial mode.
  CartesianGrid g(n, 2, 1, 1. / n);
  const double diffusivity = .25;
  std::vector<double> uv(2 * g.count);
  for (int i = 0; i < g.count; ++i) {
    uv[i] = std::cos(pi * (i % n + .5) / n);
    uv[i + g.count] = -uv[i];
  }
  CoupledDiffusion3 op;
  const double end = .1;
  const int steps = n * n / 4;
  for (int i = 0; i < steps; ++i)
    op.Advance(
        g, uv, i * end / steps, end / steps, diffusivity, -1.,
        [=](int, double, double u, double, auto, double lap) { return diffusivity * lap - u; });
  const double a = 1 + diffusivity * pi * pi;
  double e = 0;
  for (int i = 0; i < g.count; ++i) {
    const double exact = std::cos(pi * (i % n + .5) / n) * std::exp(-a * end);
    e = std::max(e, std::abs(uv[i] - exact));
    e = std::max(e, std::abs(uv[g.count + i] - exact * ((a - 1) * std::exp(end) - a)));
  }
  return e;
}
void Water() {
  const CartesianGrid g(96, 6, 1);
  std::vector<WaterColumn> u(g.count, {1, 0, 0});
  ShallowWater2 solver;
  auto walls = [](int, int) { return false; };
  solver.Advance(g, u, 1, .1, walls);
  for (auto q : u) Check(q.depth == 1 && q.qx == 0 && q.qy == 0);
  for (int i = 0; i < g.count; ++i)
    if (i % g.nx >= 48) u[i] = {};
  double t = 0;
  for (int i = 0; i < 130; ++i) t += solver.Advance(g, u, 1, .2, walls);
  double mass = 0;
  for (int i = 0; i < g.count; ++i) {
    Check(u[i].depth >= 0 && std::isfinite(u[i].qx) && std::abs(u[i].qy) < 1.e-12);
    mass += u[i].depth;
  }
  // Ritter rarefaction into a dry bed (h=g=1), away from the front.
  double error = 0;
  int samples = 0;
  for (int i = 0; i < g.nx; ++i) {
    const double xi = (i + .5 - 48) / t;
    if (xi < -.6 || xi > 1.3) continue;
    error += std::abs(u[i].depth - (2 - xi) * (2 - xi) / 9);
    ++samples;
  }
  std::cout << "dam break mean absolute depth error " << error / samples << ", mass drift "
            << mass - 288 << std::endl;
  Check(std::abs(mass - 288) < 1.e-10 && samples > 8 && error / samples < .035);
  std::fill(u.begin(), u.end(), WaterColumn{});
  u[0].depth = 1;
  u[3].depth = (std::numeric_limits<double>::denorm_min)();
  solver.Advance(g, u, 1, .1, walls);
  for (const auto& q : u) Check(q.depth >= 0 && std::isfinite(q.qx) && std::isfinite(q.qy));
  u[0].depth = -1;
  Reject([&] { solver.Advance(g, u, 1, .1, walls); });
}
void Coupling() {
  CartesianGrid g(9, 7, 5);
  std::vector<double> pair(2 * g.count);
  pair[1] = 1;
  CoupledDiffusion3 op;
  for (int i = 0; i < 20; ++i)
    op.Advance(g, pair, .1 * i, .1, .8, -.7, [](int, double, double p, double v, auto, double lap) {
      return .2 * lap + .5 * (v - p);
    });
  const auto mid = pair.begin() + g.count;
  Check(std::abs(.7 * std::accumulate(pair.begin(), mid, 0.) + std::accumulate(mid, pair.end(), 0.) -
                 .7) < 1.e-12);
  Check(pair[g.count + 1] > .01 && pair[0] > 0);
}
}  // namespace
int main() {
  Rate("standing wave", Wave, 20, 3.8);
  Rate("diffusion", Diffusion, 16, 1.93);
  Rate("Poisson", Poisson, 12, 1.95);
  Rate("shrinking sphere", Sphere, 28, 1.65);
  Rate("shallow standing wave", SurfaceWave, 48, 1.5);
  Rate("coupled diffusion", CoupledMode, 16, 1.9);
  Water();
  Coupling();
  Reject([] { CartesianGrid(40000, 60000, 1); });
  Reject([] { CartesianGrid(3, 3, 1, 0.); });
  CartesianGrid g(4, 4, 1);
  std::vector<double> v(g.count);
  std::vector<unsigned char> fixed(g.count);
  Reject([&] { SolvePoisson3(g, fixed, v, v); });
  Reject([&] { EnoNormalMotion3().Advance(g, v, 0, .4, 1, [](int, double) { return 1.; }); });
  Reject([&] {
    WaveEquation2().Advance(g, v, v, 0, .5, 1, [](int, double, double, double) { return 0.; });
  });
  return 0;
}

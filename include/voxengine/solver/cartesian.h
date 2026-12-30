#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "voxengine/math/rk2.h"

namespace veng {
// Uniform x-fast local solve domain. Singleton axes have zero normal flux.
class CartesianGrid {
 public:
  const int nx, ny, nz;
  const double dx;
  const int count;
  CartesianGrid(int x, int y, int z, double spacing = 1.)
      : nx(x), ny(y), nz(z), dx(spacing), count(CheckedSize(x, y, z, spacing)) {}
  int Index(int x, int y, int z = 0) const { return x + nx * (y + ny * z); }
  std::array<int, 3> Point(int i) const { return {i % nx, i / nx % ny, i / (nx * ny)}; }
  int Stride(int axis) const { return axis == 0 ? 1 : axis == 1 ? nx : nx * ny; }
  int Size(int axis) const { return axis == 0 ? nx : axis == 1 ? ny : nz; }
  template <class F>
  void Faces(int i, F f) const {
    const auto p = Point(i);
    for (int a = 0; a < 3; ++a) {
      if (p[a]) f(i - Stride(a), a, -1);
      if (p[a] + 1 < Size(a)) f(i + Stride(a), a, 1);
    }
  }
  template <class T>
  void Check(const std::vector<T>& v) const {
    if (v.size() != static_cast<std::size_t>(count))
      throw std::invalid_argument("Cartesian field size mismatch");
  }
  static void CheckStep(double dt, double limit) {
    if (!(dt > 0 && dt <= limit && std::isfinite(dt)))
      throw std::invalid_argument("invalid or unstable time step");
  }

 private:
  static int CheckedSize(int x, int y, int z, double h) {
    if (x <= 0 || y <= 0 || z <= 0 || x > (std::numeric_limits<int>::max)() / y / z ||
        !std::isnormal(h * h) || h <= 0)
      throw std::invalid_argument("invalid Cartesian grid");
    return x * y * z;
  }
};

// Reusable storage for the two SSP stages. Evaluate the RHS at t and t+dt.
class SspRk2 {
  std::vector<double> stage, rate;

 public:
  template <class Rhs>
  void Advance(std::vector<double>& u, double t, double dt, Rhs rhs) {
    if (!(dt > 0) || !std::isfinite(t + dt)) throw std::invalid_argument("invalid RK interval");
    stage.resize(u.size());
    rate.resize(u.size());
    auto evaluate = [&](const std::vector<double>& state, double time) {
      rhs(state, time, rate);
      if (rate.size() != u.size()) throw std::invalid_argument("invalid RHS size");
    };
    evaluate(u, t);
    RungeKutta2Stage1(u.begin(), u.end(), rate.begin(), dt, stage.begin());
    evaluate(stage, t + dt);
    RungeKutta2Stage2(u.begin(), u.end(), rate.begin(), stage.begin(), dt, u.begin());
  }
};
}  // namespace veng

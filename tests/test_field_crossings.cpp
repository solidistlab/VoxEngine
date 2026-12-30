#include <voxengine/field/ops/crossings.h>
#include <voxengine/math/differential.h>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
void Check(bool ok) {
  if (!ok) throw std::runtime_error("field stencil mismatch");
}

void Derivatives() {
  auto exterior = [](double v) { return v == 1000; };
  auto active = [](double v) { return std::abs(v) < 100; };
  const auto d = veng::GradientHessian3([](const auto& p) {
    const double x = p[0], y = p[1], z = p[2];
    return x + 2*y - 3*z + 2*x*x - 4*y*y + 3*z*z + x*y + 4*x*z - y*z;
  }, exterior, active);
  const auto& h = d.hessian;
  Check(d.gradient == std::array<double, 3>{1, 2, -3});
  Check(h.xx == 4 && h.yy == -8 && h.zz == 6);
  Check(h.xy == 1 && h.xz == 4 && h.yz == -1);
  const auto edge = veng::GradientHessian3([](const auto& p) {
    if (p[0] > 0) return 1000.0;
    if (p[1] > 0) return 200.0;
    return 2.0*p[0] + 4.0*p[1];
  }, exterior, active);
  Check(edge.gradient[0] == 1 && edge.gradient[1] == 4);
  Check(edge.hessian.xx == -2 && edge.hessian.yy == 0);
  const auto missing = veng::GradientHessian3([](const auto& p) {
    if (p[0] > 0 || p[1] < 0) return std::numeric_limits<double>::quiet_NaN();
    return 2.0*p[0] + 4.0*p[1];
  }, exterior, active);
  Check(missing.gradient[0] == 2 && missing.gradient[1] == 4);
  Check(missing.hessian.xx == -2 && missing.hessian.yy == 0);
}

void Crossings() {
  const float line[]{-1, 1, -3, 0, -1, 100, 2, -2};
  std::vector<int> sides;
  std::vector<double> heights;
  auto valid = [](float value) { return std::abs(value) < 100; };
  veng::ForEachZeroCrossing(6, [&](std::ptrdiff_t i) { return line[i + 1]; }, valid,
      [](std::ptrdiff_t i) { return static_cast<double>(i) - 2.0; },
      [&](std::ptrdiff_t, int side, double height) {
        sides.push_back(side);
        heights.push_back(height);
      });
  Check(sides == std::vector<int>{1, -1, 1, -1, 1});
  Check(heights == std::vector<double>{-1.75, -2.5, 0, 0, 3.5});
  const float samples[3][2]{{-1, -1}, {-1, -3}, {2, -100}};
  const auto axes = veng::NearestAxisCrossings3(1.0f,
      [&](int axis, int side) { return samples[axis][side > 0]; }, valid);
  Check(axes.count == 2 && !axes.crossing[2]);
  Check(axes.intercept[0] == -0.5f && axes.intercept[1] == 0.25f);
  const auto exact = veng::NearestAxisCrossings3(-1.0f, [](int, int) { return 0.0f; }, valid);
  Check(exact.count == 3 && exact.intercept[2] == -1.0f);
}
}

int main() {
  Derivatives();
  Crossings();
  std::cout << "Differentials and directed crossings passed\n";
}

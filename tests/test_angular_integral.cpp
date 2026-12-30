#include <voxengine/math/angular_integral.h>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
constexpr double pi = 3.141592653589793;
constexpr veng::AngularTolerance tolerance{0.001, 2.0, 0.003490658503988659};

void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

void PeriodicSampling() {
  std::vector<double> angles;
  const auto sample = [&](double angle) {
    angles.push_back(angle);
    return veng::AngularSample{3.0, 2.0};
  };
  const auto full = veng::IntegrateAngle(0.0, 2 * pi, 4, tolerance, sample);
  Check(angles == std::vector<double>{0.0, pi / 2, pi, 1.5 * pi}, "seam sampled twice");
  Check(full.value == 3.0 && full.weight == 2.0, "full turn normalization");

  angles.clear();
  const auto half = veng::IntegrateAngle(1.5 * pi, -pi, 2, tolerance, sample);
  Check(angles == std::vector<double>{1.5 * pi, 2 * pi, 2.5 * pi}, "wrapped arc");
  Check(half.value == 1.5 && half.weight == 1.0, "half turn normalization");

  angles.clear();
  const auto empty = veng::IntegrateAngle(1.0, 0.0, 1, tolerance, sample);
  Check(angles.empty() && empty.value == 0.0 && empty.weight == 0.0, "empty arc");
}

void Subdivision() {
  std::vector<double> angles;
  const auto result = veng::IntegrateAngle(0.0, 1.0, 1, {0.0, 0.0, 0.5},
      [&](double x) {
        angles.push_back(x);
        return veng::AngularSample{x, x * x};
      });
  Check(angles == std::vector<double>{0.0, 1.0, 0.5, 0.25, 0.75}, "subdivision order");
  Check(std::fabs(result.value - 0.5 / (2 * pi)) < 1e-15 &&
        std::fabs(result.weight - 0.34375 / (2 * pi)) < 1e-15, "trapezoid sums");
  for (const auto endpoints : {veng::AngularSample{0.0, 0.001},
                               veng::AngularSample{98.0, 100.0}}) {
    int calls = 0;
    veng::IntegrateAngle(0.0, 1.0, 1, tolerance, [&](double x) {
      ++calls;
      return veng::AngularSample{x == 0.0 ? endpoints.value : endpoints.weight, x};
    });
    Check(calls == 2, "inclusive absolute and relative tolerances");
  }
}

void PartialPrecision() {
  const auto sample = [](double x) {
    return veng::AngularSample{x == 0.0 ? 1.00000005 : -1.0, 2.0};
  };
  const veng::AngularTolerance coarse{3.0, 0.0, 0.01};
  const auto single = veng::IntegrateAngle<float>(0.0, pi, 1, coarse, sample);
  const auto precise = veng::IntegrateAngle(0.0, pi, 1, coarse, sample);
  Check(single.value == 0.0 && precise.value > 0.0, "round endpoints separately");
  Check(single.weight == 1.0 && precise.weight == 1.0, "weight changed");
}
}  // namespace

int main() {
  try {
    PeriodicSampling();
    Subdivision();
    PartialPrecision();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

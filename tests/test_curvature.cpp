#include <voxengine/math/curvature.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
void Near(double actual, double expected) { Check(std::fabs(actual - expected) < 1e-12, "analytic curvature mismatch"); }
}
int main() {
  try {
    Near(veng::LevelSetCurvature3D(std::array<double, 3>{2, -3, 4}, veng::SymmetricHessian3<double>{}), 0);
    for (double radius : {1.0, 2.0, 4.0}) {
      Near(veng::LevelSetCurvature3D(std::array<double, 3>{2 * radius, 0, 0},
                                   veng::SymmetricHessian3<double>{2, 2, 2, 0, 0, 0}), 2 / radius);
      Near(veng::LevelSetCurvature3D(std::array<double, 3>{-2 * radius, 0, 0},
                                   veng::SymmetricHessian3<double>{-2, -2, -2, 0, 0, 0}), -2 / radius);
      Near(veng::LevelSetCurvature3D(std::array<double, 3>{2 * radius, 0, 0},
                                   veng::SymmetricHessian3<double>{2, 2, 0, 0, 0, 0}), 1 / radius);
    }
    // Sphere Hessian at the rotated normal is (I - n*n^T)/R.
    const std::array<double, 3> normal{0.6, 0.8, 0};
    const veng::SymmetricHessian3<double> h{0.128, 0.072, 0.2, -0.096, 0, 0};
    Near(veng::LevelSetCurvature3D(normal, h), 0.4);
    Near(veng::LevelSetCurvature3D(std::array<double, 3>{2.4, 3.2, 0},
        veng::SymmetricHessian3<double>{0.512, 0.288, 0.8, -0.384, 0, 0}), 0.4);
    Check(std::isnan(veng::LevelSetCurvature3D(std::array<float, 3>{}, veng::SymmetricHessian3<float>{})),
          "zero gradient was silently regularized");
    Near(veng::LevelSetCurvature3D<float, double>(std::array<float, 3>{2, 0, 0},
        veng::SymmetricHessian3<float>{2, 2, 2, 0, 0, 0}), 2);
    const auto extended = veng::LevelSetCurvature3D(std::array<long double, 3>{1, 0, 0},
        veng::SymmetricHessian3<long double>{0, 0.5L, 0.5L, 0, 0, 0});
    Check(extended == 1, "long-double curvature unsupported");
    std::cout << "plane/sphere/cylinder curvature, orientation, scaling and precision policies passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

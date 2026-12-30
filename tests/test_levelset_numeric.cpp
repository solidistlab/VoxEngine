#include <voxengine/math/eno2.h>
#include <voxengine/math/eikonal.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
void Near(double actual, double expected) { Check(std::fabs(actual - expected) < 1e-12, "analytic numeric result mismatch"); }
}
int main() {
  try {
    const auto linear = veng::Eno2OneSidedDerivatives(-1.0, 1.0, 3.0, 5.0, 7.0);
    Near(linear.minus, 2.0); Near(linear.plus, 2.0);
    const auto quadratic = veng::Eno2OneSidedDerivatives(4.0, 1.0, 0.0, 1.0, 4.0);
    Near(quadratic.minus, 0.0); Near(quadratic.plus, 0.0);
    const auto one_side = veng::Eno2OneSidedDerivatives(-2.0, -1.0, 0.0, 40.0, 40.0,
        [](double v) { return v == 40 ? veng::StencilSampleState::Excluded : veng::StencilSampleState::Usable; });
    Near(one_side.minus, 1.0); Near(one_side.plus, 1.0);
    const auto excluded = veng::Eno2OneSidedDerivatives(40.0, 40.0, 0.0, 40.0, 40.0,
        [](double) { return veng::StencilSampleState::Excluded; });
    Near(excluded.minus, 0.0); Near(excluded.plus, 0.0);
    Near(veng::SolveIsotropicEikonal(std::array<double, 1>{2}, 1, 0.25), 2.25);
    Near(veng::SolveIsotropicEikonal(std::array<double, 2>{0, 0}, 2, 1.0), 1 / std::sqrt(2.0));
    Near(veng::SolveIsotropicEikonal(std::array<double, 3>{0, 0, 0}, 3, 1.0), 1 / std::sqrt(3.0));
    Near(veng::SolveIsotropicEikonal(std::array<double, 3>{3, 1, 2}, 3, 1.0), 2.0);
    Near(veng::SolveIsotropicEikonal(std::array<double, 3>{0, 0, 19}, 2, 1.0), 1 / std::sqrt(2.0));
    bool rejected = false;
    try { (void)veng::SolveIsotropicEikonal(std::array<float, 2>{}, 0, 1.0f); }
    catch (const std::invalid_argument&) { rejected = true; }
    Check(rejected, "empty Eikonal stencil was accepted");
    std::cout << "ENO2/Eikonal analytic checks passed\n";
  } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}

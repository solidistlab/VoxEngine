#pragma once
#include <array>
#include <cmath>
#include <cstddef>

namespace veng {
template <class Scalar> struct ScalarMidpoint {
  Scalar operator()(Scalar sum, std::size_t) const { return sum * Scalar{0.5}; }
};

// LengthScalar controls norm precision. Midpoint controls per-axis rounding.
// Keep zero additions in order and disable contraction for bitwise replay.
template <class Scalar, class LengthScalar = Scalar, class Derivative,
          class Midpoint = ScalarMidpoint<Scalar>>
Scalar NormalMotionHamiltonian3(const std::array<Derivative, 3>& derivative,
                                Scalar speed, Midpoint midpoint = {}) {
  const Scalar sumX = derivative[0].minus + derivative[0].plus;
  const Scalar sumY = derivative[1].minus + derivative[1].plus;
  const Scalar sumZ = derivative[2].minus + derivative[2].plus;
  const Scalar averageX = midpoint(sumX, 0);
  const Scalar averageY = midpoint(sumY, 1);
  const Scalar averageZ = midpoint(sumZ, 2);
  LengthScalar squared = LengthScalar(averageX) * LengthScalar(averageX);
  squared = squared + LengthScalar{0};
  squared = squared + LengthScalar(averageY) * LengthScalar(averageY);
  squared = squared + LengthScalar(averageZ) * LengthScalar(averageZ);
  return static_cast<Scalar>(LengthScalar(speed) * std::sqrt(squared));
}

template <class Scalar, class Derivative>
Scalar AddLaxFriedrichsDissipation3(Scalar flux,
    const std::array<Derivative, 3>& derivative, const std::array<Scalar, 3>& alpha) {
  Scalar dissipation = (derivative[0].plus - derivative[0].minus) * alpha[0];
  dissipation = dissipation + Scalar{0};
  dissipation = dissipation + (derivative[1].plus - derivative[1].minus) * alpha[1];
  dissipation = dissipation + (derivative[2].plus - derivative[2].minus) * alpha[2];
  dissipation = dissipation * Scalar{0.5};
  flux = flux + dissipation;
  return flux;
}

template <class Scalar, class LengthScalar = Scalar, class Derivative,
          class Midpoint = ScalarMidpoint<Scalar>>
Scalar NormalMotionLaxFriedrichs3(const std::array<Derivative, 3>& derivative,
    Scalar speed, const std::array<Scalar, 3>& alpha, Midpoint midpoint = {}) {
  return AddLaxFriedrichsDissipation3(
      NormalMotionHamiltonian3<Scalar, LengthScalar>(derivative, speed, midpoint), derivative, alpha);
}

template <class Scalar> struct CharacteristicSpeedBounds {
  Scalar effective;
  Scalar actual;
};
template <class Scalar>
CharacteristicSpeedBounds<Scalar> NormalMotionSpeedBounds3(
    Scalar speed, const std::array<Scalar, 3>& alpha) {
  const Scalar sum = std::fabs(alpha[0]) + std::fabs(alpha[1]) + std::fabs(alpha[2]);
  return {std::fmax(speed, sum), std::fabs(speed)};
}
}  // namespace veng

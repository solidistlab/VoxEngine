#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace veng {
// Evaluate opposing upwind branches in order using the supplied cap and missing time.
inline double SolveDirectionalEikonal3(
    double farTime, const std::array<double, 6>& neighbourTimes,
    std::array<double, 6> axisRates, double farLimit) {
  const double original = farTime;
  std::array<double, 3> rates{}, times{}, oneAxis{};
  unsigned count = 0;
  for (unsigned axis = 0; axis < 3; ++axis) {
    const double firstTime = neighbourTimes[2 * axis];
    const double secondTime = neighbourTimes[2 * axis + 1];
    const double firstRate = axisRates[axis + 3];
    const double secondRate = axisRates[axis];
    double chosenTime = farLimit, chosenRate = 1.0, candidate = farLimit;
    if (original > firstTime && firstRate != 0.0) {
      chosenTime = firstTime;
      chosenRate = firstRate;
      candidate = 1.0 / firstRate + firstTime;
    }
    if (original > secondTime && secondRate != 0.0) {
      if (chosenTime != farLimit &&
          ((secondTime > firstTime && secondRate > firstRate) ||
           (firstTime > secondTime && firstRate > secondRate)) &&
          (count > 0 || axis != 2)) {
        auto withoutFirst = axisRates;
        withoutFirst[axis + 3] = 0.0;
        const double first = SolveDirectionalEikonal3(original, neighbourTimes,
                                                      withoutFirst, farLimit);
        auto withoutSecond = axisRates;
        withoutSecond[axis] = 0.0;
        const double second = SolveDirectionalEikonal3(original, neighbourTimes,
                                                       withoutSecond, farLimit);
        return std::min(first, second);
      }
      const double secondCandidate = 1.0 / secondRate + secondTime;
      if (candidate > secondCandidate) {
        chosenTime = secondTime;
        chosenRate = secondRate;
        candidate = secondCandidate;
      }
    }
    if (original > chosenTime) {
      rates[count] = chosenRate;
      times[count] = chosenTime;
      oneAxis[count] = candidate;
      ++count;
    }
  }
  if (!count) return original;
  if (count == 1) return std::min(original, oneAxis[0]);

  for (unsigned i = 0; i + 1 < count; ++i)
    for (unsigned j = i + 1; j < count; ++j)
      if (times[i] > times[j]) {
        std::swap(times[i], times[j]);
        std::swap(rates[i], rates[j]);
        std::swap(oneAxis[i], oneAxis[j]);
      }

  double result = oneAxis[0];
  if (result > times[1]) {
    const double r0 = rates[0] * rates[0];
    const double r1 = rates[1] * rates[1];
    const double a = r0 + r1;
    const double b = -2.0 * (r0 * times[0] + r1 * times[1]);
    const double c = r0 * times[0] * times[0] + r1 * times[1] * times[1] - 1.0;
    const double disc = b * b - 4.0 * a * c;
    result = std::min(result,
                      disc >= 0.0 ? (std::sqrt(disc) - b) * 0.5 / a : farLimit);
    if (count == 3 && result > times[2]) {
      const double r2 = rates[2] * rates[2];
      const double aa = a + r2;
      const double bb = -2.0 * (r0 * times[0] + r1 * times[1] + r2 * times[2]);
      const double cc = r0 * times[0] * times[0] + r1 * times[1] * times[1] +
                        r2 * times[2] * times[2] - 1.0;
      const double d = bb * bb - 4.0 * aa * cc;
      result = std::min(result,
                        d >= 0.0 ? (std::sqrt(d) - bb) * 0.5 / aa : farLimit);
    }
  }
  return std::min(original, result);
}
}  // namespace veng

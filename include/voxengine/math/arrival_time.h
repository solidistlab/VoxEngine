#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include "voxengine/math/weighted_eikonal.h"
namespace veng {
struct DirectionalArrivalResult { double time; double lower; };
struct DirectionalArrivalQuadratic {
  double operator()(const std::array<double,3>& times,
      const std::array<double,3>& rates, std::size_t count, double farLimit) const {
    return SolveWeightedQuadratic3(times,rates,count,farLimit);
  }
};
// Preserve neighbor order and the lower value from the opposing branch.
template<class Quadratic = DirectionalArrivalQuadratic>
DirectionalArrivalResult SolveDirectionalArrival3(double original,
    const std::array<double,6>& neighbors, const std::array<double,6>& axisRates,
    double farLimit, Quadratic quadratic = {})
{
  original = std::min<double>(farLimit, original);
  std::array<double, 3> selectedNeighbors{};
  std::array<double, 3> selectedRates{};
  std::array<double, 3> oneDimensional{};
  size_t selectedCount = 0;
  double lower = farLimit;

  for (size_t dimension = 0; dimension < 3; ++dimension) {
    const double negativeTime = neighbors[2 * dimension];
    const double positiveTime = neighbors[2 * dimension + 1];
    const double negativeRate = axisRates[dimension + 3];
    const double positiveRate = axisRates[dimension];
    double chosenTime = farLimit;
    double chosenRate = 1.0;
    double candidate = farLimit;

    if (original > negativeTime && negativeRate != 0.0) {
      chosenTime = negativeTime;
      chosenRate = negativeRate;
      candidate = negativeTime + 1.0 / negativeRate;
    }
    if (original > positiveTime && positiveRate != 0.0) {
      if (chosenTime != farLimit &&
          ((positiveTime > negativeTime && positiveRate > negativeRate) ||
           (negativeTime > positiveTime && negativeRate > positiveRate)) &&
          (selectedCount != 0 || dimension != 2)) {
        auto withoutNegative = axisRates;
        withoutNegative[dimension + 3] = 0.0;
        const DirectionalArrivalResult first =
            SolveDirectionalArrival3(original, neighbors, withoutNegative, farLimit, quadratic);
        auto withoutPositive = axisRates;
        withoutPositive[dimension] = 0.0;
        const DirectionalArrivalResult second =
            SolveDirectionalArrival3(original, neighbors, withoutPositive, farLimit, quadratic);
        if (first.time <= second.time) {
          return {first.time, second.lower};
        }
        return {second.time, first.lower};
      }
      const double positiveCandidate =
          positiveTime + 1.0 / positiveRate;
      if (candidate > positiveCandidate) {
        chosenTime = positiveTime;
        chosenRate = positiveRate;
        candidate = positiveCandidate;
      }
    }
    if (original > chosenTime) {
      selectedNeighbors[selectedCount] = chosenTime;
      selectedRates[selectedCount] = chosenRate;
      oneDimensional[selectedCount] = candidate;
      ++selectedCount;
      lower = std::min(lower, chosenTime);
    }
  }

  if (selectedCount == 0) return {original, farLimit};
  // Stable ordering preserves ties and single-axis candidates.
  const auto swapSelected = [&](size_t left, size_t right) {
    std::swap(selectedNeighbors[left], selectedNeighbors[right]);
    std::swap(selectedRates[left], selectedRates[right]);
    std::swap(oneDimensional[left], oneDimensional[right]);
  };
  if (selectedCount >= 2 && selectedNeighbors[0] > selectedNeighbors[1]) {
    swapSelected(0, 1);
  }
  if (selectedCount == 3 && selectedNeighbors[1] > selectedNeighbors[2]) {
    swapSelected(1, 2);
  }
  if (selectedCount == 3 && selectedNeighbors[0] > selectedNeighbors[1]) {
    swapSelected(0, 1);
  }

  double result = oneDimensional[0];
  if (selectedCount >= 2 &&
      result > selectedNeighbors[1]) {
    result = std::min(
        result, quadratic(selectedNeighbors, selectedRates, 2, farLimit));
  }
  if (selectedCount == 3 &&
      result > selectedNeighbors[2]) {
    result = std::min(
        result, quadratic(selectedNeighbors, selectedRates, 3, farLimit));
  }
  if (result < farLimit) {
    return {std::min(result, original), lower};
  }
  return {original, lower};
}
} // namespace veng

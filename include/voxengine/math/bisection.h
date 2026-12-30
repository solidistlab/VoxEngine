#pragma once
#include <array>


namespace veng {

// Supply a valid bracket and at least one iteration. The comparator breaks ties.
template <class Scalar, class Math, class Upper>
Scalar BisectOrdered(Scalar lower, Scalar upper, unsigned iterations,
                     Scalar half, Math math, Upper useUpper) {
  Scalar middle{};
  for (unsigned iteration = 0; iteration < iterations; ++iteration) {
    middle = math.Mul(math.Add(lower, upper), half);
    if (useUpper(middle))
      upper = middle;
    else
      lower = middle;
  }
  return middle;
}

}  // namespace veng

#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>


#include "voxengine/math/time_step.h"

namespace veng {
enum class Rk2AttemptDisposition { Retry, ApplyStep2, ApplyStep2ThenThrow, ReturnWithoutStep2 };
inline Rk2AttemptDisposition ClassifyRk2Attempt(bool accepted, uint32_t attempt,
    uint32_t limit, Rk2AttemptDisposition acceptedAtLimit,
    Rk2AttemptDisposition rejectedAtLimit) {
  if (accepted) return attempt == limit ? acceptedAtLimit : Rk2AttemptDisposition::ApplyStep2;
  return attempt < limit ? Rk2AttemptDisposition::Retry : rejectedAtLimit;
}

template <class Attempt, class Selection> struct AdaptiveFieldAttempt {
  Attempt value;
  Selection selection;
  Rk2AttemptDisposition disposition;
  uint32_t retries = 0;
  bool accepted = false;
};

}  // namespace veng

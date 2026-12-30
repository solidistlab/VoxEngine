#pragma once

#include <cmath>
#include <stdexcept>
#include "voxengine/field/adapt/sparse_grid.h"

using Grid = veng::SparseGrid3<float>;
using P = veng::Coord3i;

inline void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

template<class Error, class F>
void Reject(F call) {
  try { call(); }
  catch (const Error&) { return; }
  throw std::runtime_error("invalid input accepted");
}

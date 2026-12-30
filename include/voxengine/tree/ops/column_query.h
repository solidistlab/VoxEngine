#pragma once
#include <optional>

namespace veng {
template <class Handle, class Child, class Width, class Classify>
double QueryTreeColumn(Handle root, double x, double y, unsigned depth,
                       bool reverse, double missing, Child child,
                       Width halfWidth, Classify classify) {
  const auto walk = [&](auto&& self, Handle handle, double px, double py,
                        unsigned level) -> double {
    if (auto terminal = classify(handle, px, py, level)) return *terminal;
    const double half = halfWidth(level);
    const auto visit = [&](unsigned ix, unsigned iy) -> double {
      const double localX = px - double(ix) * half,
                   localY = py - double(iy) * half;
      for (unsigned k = 0; k < 2; ++k) {
        const unsigned iz = reverse ? 1 - k : k;
        const double found = self(self, child(handle, 4 * ix + 2 * iy + iz),
                                  localX, localY, level + 1);
        if (found != missing) return found + double(iz) * half;
      }
      return missing;
    };
    if (px != px || py != py) {
      for (unsigned ix = 0; ix < 2; ++ix)
        for (unsigned iy = 0; iy < 2; ++iy) {
          const double found = visit(ix, iy);
          if (found != missing) return found;
        }
      return missing;
    }
    return visit(px < half ? 0u : 1u, py < half ? 0u : 1u);
  };
  return walk(walk, root, x, y, depth);
}
}  // namespace veng

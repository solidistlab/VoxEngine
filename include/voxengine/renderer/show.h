#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "voxengine/field/adapt/sparse_grid.h"
#include "voxengine/field/adapt/volume_topology.h"
#include "voxengine/field/ops/sparse.h"
#include "voxengine/geom/triangle_mesh.h"

namespace veng::renderer {

struct Options {
  std::string title = "VoxEngine";
  // Set false when the host manages GLFW and its window hints.
  bool manageGlfw = true;
  Affine3 transform{};
};

// Call on the main thread. Each view blocks until the window closes.
void Show(const TriangleMesh3& mesh, const Options& options = {});

// The zero isosurface and exposed voxel faces share a camera. Negative is solid.
void Show(const SparseGrid3<float>& field, const Options& options = {});

// Zero is empty. The space-separated RRGGBB entries start at label one.
void ShowLabels(const SparseGrid3<uint8_t>& labels, const std::string& palette,
                const Options& options = {});

// All callbacks run on the viewer thread. Update the supplied grid in place
// and return true to rebuild its geometry. Keys are GLFW key codes.
struct LiveView {
  std::function<bool()> update;
  std::function<void(int)> key;
  std::function<void(int, int)> overlay;
  double framesPerSecond = 12;
  double panelFraction = 0;
};

void ShowLive(const SparseGrid3<float>& field, const LiveView& live, const Options& options = {});
void ShowLiveLabels(const SparseGrid3<uint8_t>& labels, const std::string& palette,
                    const LiveView& live, const Options& options = {});

// Compare aligned grids with a shared camera. D isolates changed cells.
void Compare(const SparseGrid3<float>& before, const SparseGrid3<float>& after,
             const Options& options = {});
void CompareLabels(const SparseGrid3<uint8_t>& before, const SparseGrid3<uint8_t>& after,
                   const std::string& palette, const Options& options = {});

template <uint32_t Width>
void Show(const SparseGrid3<float, Width>& field, const Options& options = {}) {
  Show(MapSparse<SparseGrid3<float>>(field, [](float x) { return x; }), options);
}

template <uint32_t Width>
void ShowLabels(const SparseGrid3<uint8_t, Width>& labels, const std::string& palette,
                const Options& options = {}) {
  ShowLabels(MapSparse<SparseGrid3<uint8_t>>(labels, [](uint8_t x) { return x; }), palette, options);
}

template <uint32_t From, uint32_t To>
void Compare(const SparseGrid3<float, From>& before, const SparseGrid3<float, To>& after,
             const Options& options = {}) {
  const auto same = [](float x) { return x; };
  Compare(MapSparse<SparseGrid3<float>>(before, same), MapSparse<SparseGrid3<float>>(after, same),
          options);
}

template <uint32_t From, uint32_t To>
void CompareLabels(const SparseGrid3<uint8_t, From>& before, const SparseGrid3<uint8_t, To>& after,
                   const std::string& palette, const Options& options = {}) {
  const auto same = [](uint8_t x) { return x; };
  CompareLabels(MapSparse<SparseGrid3<uint8_t>>(before, same),
                MapSparse<SparseGrid3<uint8_t>>(after, same), palette, options);
}
}  // namespace veng::renderer

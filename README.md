# VoxEngine

[简体中文](README.zh-CN.md) · [Examples](examples/README.md) · [C++ and Python reference](docs/reference.md) · [Benchmarks](benchmarks/README.md) · [Apache-2.0](LICENSE)

VoxEngine is a C++17 library for building, editing and simulating sparse voxel fields.
Represent a solid as a signed distance field, cut it with another shape, and extract
a triangle mesh. Store labels, distances and temperatures together, with shared
or independent trees.

![Metropolis, a generated voxel city with two bridges across the harbor](docs/images/metropolis.png)

[Metropolis](examples/README.md#explore-a-large-city) spans **524,288 × 524,288 × 256** cells.
The viewer traverses a directed acyclic graph (DAG) in which repeated buildings
and districts share subtrees. A dense byte per cell would take 64 TiB.
In this procedural scene, 12,041,462,584 spatial leaf blocks share 5,619 unique
leaves. The VSG1 snapshot is 30.1 MiB. This example relies heavily on repetition.
Run `voxengine_metropolis --check` to reproduce the counts.

## Carve a solid

Inside a solid, the signed distance is negative. Subtracting a second sphere
opens a recess in the first. `ExtractSurface` triangulates the zero level set.

```cpp
#include <voxengine/field/adapt/sparse_grid.h>
#include <voxengine/field/ops/mesh.h>
#include <voxengine/field/ops/sparse.h>

int main() {
  using Grid = veng::SparseGrid3<float>;
  auto body = veng::SphereSdf<Grid>({0, 0, 0}, 12, 1, 4);
  auto tool = veng::SphereSdf<Grid>({9, 0, 0}, 6, 1, 4);
  auto cut = veng::BooleanSdf(body, tool, veng::SparseBoolean::Difference);
  auto mesh = veng::ExtractSurface(cut);
  return mesh.faces.empty();
}
```

The core is header-only and needs only the C++ standard library. To run the
[complete example](tests/package/main.cpp) from the repository root, use CMake 3.20+
and a C++17 compiler in a Linux shell or Visual Studio Developer PowerShell.

```sh
cmake -S . -B build -DVOXENGINE_BUILD_TESTS=OFF
cmake --install build --prefix "$PWD/local"
cmake -S tests/package -B build/carve -DCMAKE_PREFIX_PATH="$PWD/local"
cmake --build build/carve --config Release
ctest --test-dir build/carve -C Release --output-on-failure
```

In a CMake project with an existing target named `my_app`, link the installed package.

```cmake
find_package(VoxEngine CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE VoxEngine::VoxEngine)
```

For a source checkout, replace `find_package` with `add_subdirectory(path/to/voxengine)`.
Both expose the same target. The installed package includes the core and optional
Zstandard support. Build the viewer, Python module and D3D11 backend from source.

## Explore the examples

![The same six-legged crawler with its panels intact and with one side exposed](docs/images/crawler.png)

[Inspection crawler](examples/mech.cpp) stores five fields on one topology.
The right view restores the frame under the panels and sensors on one side.
Press **D** to highlight changed voxels.

```sh
cmake -S . -B build-view -G Ninja -DCMAKE_BUILD_TYPE=Release -DVOXENGINE_BUILD_EXAMPLES=ON -DVOXENGINE_BUILD_TESTS=OFF
cmake --build build-view --parallel 4
build-view/examples/voxengine_mech --compare
build-view/examples/voxengine_metropolis --check
build-view/examples/voxengine_gyroid --live
```

These commands use Ninja. The examples need desktop OpenGL and GLFW 3.3+.
CMake can fetch GLFW 3.4. See [renderer setup](docs/reference.md#standalone-renderer)
for offline builds. `--check` runs without opening a window.

![Ice melting, corrosion, waves, electric potential, crystal growth and flooding](docs/images/solvers.png)

The [13 examples](examples/README.md) include eight interactive solvers.
Pause with **Space**, advance one step with **N**, and compare the result with the
initial state using **Home**. See the [refinement tests](tests/test_pde_accuracy.cpp)
for the numerical checks behind the demos.

## Choose a starting point

| Task | Where to start |
| --- | --- |
| Store custom values and tune leaf sizes | [Sparse grids](docs/reference.md#sparse-grids) |
| Edit repeated geometry without expanding the whole tree | [DAG lattice](examples/README.md#measure-sharing-without-expanding-the-grid) |
| Convert meshes, evolve surfaces or solve grid equations | [Grid operations](docs/reference.md#sparse-grids) and [solvers](docs/reference.md#grid-solvers) |
| Use Python 3.10+ | [Build the bindings](docs/reference.md#python-fields) |
| Measure runtime and peak memory | [Benchmark workloads and methodology](benchmarks/README.md) |

VoxEngine 0.1.0 uses the VSG1 format. The API and file format may change in future versions.

## License

Copyright © 2026 [solidistlab](https://github.com/solidistlab).

VoxEngine's code, examples, documentation and screenshots are licensed under the
[Apache License, Version 2.0](LICENSE) (`Apache-2.0`). You can use VoxEngine in
commercial applications and distribute modified versions without publishing your source.

When redistributing VoxEngine, include the license and the applicable attribution
from [NOTICE](NOTICE). Clearly mark modified files and preserve relevant notices
in distributed source. See [Section 4](LICENSE) for the full conditions.

Third-party components retain their [own licenses](THIRD_PARTY_NOTICES.md).

[Build and test](CONTRIBUTING.md) · [Changes](CHANGELOG.md) · [Security](SECURITY.md)

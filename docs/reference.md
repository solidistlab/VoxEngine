# VoxEngine reference

[Getting started](../README.md) · [Examples](../examples/README.md) · [Benchmarks](../benchmarks/README.md)

All build commands use the repository root. C++ symbols are in namespace `veng`.

[Sparse grids](#sparse-grids) · [Multi-field volumes](#multi-field-volumes) · [Renderer](#standalone-renderer) · [Python](#python-fields) · [Tree algorithms](#generic-algorithms) · [Grid solvers](#grid-solvers) · [Level sets](#level-set-foundation)

## Leaf values and tree edits

`LeafValueTraits<T>` defines paired value hashing and equality;
the default uses `std::hash<T>` and `operator==`, including floating-point
zero/NaN behavior. Equal values must have equal hashes. Integer/enum values with
unique representations retain the fast bytewise path. Consumers can specialize
`Hash`/`Equal`, or opt into `BytewiseLeafValueTraits<T>` for complete-byte identity
(including signed zero, NaN bits and initialized padding). This explicit byte
contract preserves native payload identity without imposing it on numeric fields.

Node levels represent subtree height above leaves; spatial depth belongs to a
traversal occurrence. `AttachChild` derives the new parent's height and leaves
child heights unchanged. `SetRootDirect` publishes an already-known root height,
so unreachable taller nodes do not inflate that root's depth.

`SpatialTree::EnsureLeafAt` edits unit-grid paths by rebuilding changed ancestors
bottom-up and publishing the final root. Shared occurrences and old snapshots
retain their nodes. Its optional `finalize(node, destination)` callback derives
new ancestor metadata; the default preserves existing metadata. Growth toward
negative coordinates shifts the origin and relocates the old root. Unrepresentable
growth and early terminals requiring resampling are rejected explicitly. Failed
callbacks can leave unreachable appends; root publication happens after assembly
(domain growth, if needed, happens first and is not rolled back).

## Module architecture

Include the header that declares each type or operation you use. For example,
`Matrix3` lives in `<voxengine/math/matrix3.h>` and `FixedPoint16_16` in
`<voxengine/math/fixed_point.h>`. Use `<voxengine/tree/ops/tree_import.h>`
for tree imports and `<voxengine/api/field.h>` for `api::MakeField`.

`cmake/Modules.json` lists all public headers and allowed dependencies between
modules. Tests compile every header in isolation and reject include-only
headers, undeclared files and dependencies outside the allowed modules.

`core/memory_usage.h` tracks live and peak bytes across concurrent pools.
Pair each `MemoryUsage::Add` with `Remove` for the same byte count.
`LiveBytes()` and `PeakBytes()` are sampled independently.

| Module | Responsibility |
| --- | --- |
| `core` | Coordinates, grid indexing, Morton keys, bounding boxes, allocation, sharing, interning, caches and bitmaps. |
| `tree/data`, `tree/view`, `tree/walk`, `tree/ops` | Tree-specific handles/topology, spatial snapshots, traversal and tree operations. |
| `math` | Matrices, fixed-point values, gradients, spectral algebra, angular integration, bisection, local equation updates, RK2, timesteps and system assembly. |
| `geom` | Intersections, clipping, plane fitting, surface construction and spatial acceleration. Plane fitting uses the shared spectral calculation. |
| `field/base`, `field/ops` | A backend-defined read-only field contract, sampling, neighborhoods, mapping and dependency operations. |
| `field/adapt` | Sparse block grids, tree snapshots and tree operations. |
| `levelset` | Signs, bands, fast marching and normal motion. |
| `io` | VSG1 single-field and multi-field volumes, DAG snapshots, indexing and block compression. |
| `gpu` | Optional Direct3D 11 normal motion for float fields. |
| `renderer` | Optional GLFW/OpenGL library and standalone VSG viewer. |
| `solver` | Wave scheduling, time integration, local PDE solvers, preconditioned conjugate gradients and geometric multigrid. |
| `api` | Field creation and mapping, sweeps, adaptive steps and iterative solves. |

`FieldView<Backend>` requires only `Dim`, `Value`, `Coordinate` and `Sample`.
Domain, spacing, outside values and neighborhood operations are forwarded when
used. Backend coordinates and domains are not restricted to tree indices or
cubic bounds. The backend specifies whether its storage is owned or borrowed;
copying a facade does not extend borrowed memory's lifetime. The tree adapter
captures a root snapshot and retains shared payload storage. Capture/read/write
synchronization remains explicit. The tests also use a rectangular dense backend.

`LevelSetField<View>` composes that contract with sign and band rules.
A field outside/missing-value rule is distinct from a
fixed-value or flux boundary of a discretized equation.

Use `api::MakeField` and `api::MakeLevelSet` to wrap a typed field as a level set.
`api::Sweep`, `api::SweepDirections` and `api::AdaptiveStep` control iteration
and callback order. Callers specify acceptance and publication policies.
`api::MapValues` transforms a range. `api::Solve` handles residual-based iteration.

`api::Solve` controls caller-owned updates and a nonnegative residual norm.
It evaluates initial convergence, calls one-based updates, reports nonfinite
residuals/iteration limits, and allows observer-requested stopping. Exceptions
retain completed callback side effects. Numerical convergence/nonfiniteness
has priority over observer stopping. Supply a norm and a discretized system.
The analytic two-unknown Poisson test exercises assembly and Jacobi updates
through this entry. Complete PDE assembly remains application-specific.

## Sparse grids

`SparseGrid3<T, Side>` in `field/adapt/sparse_grid.h` stores populated cubic
blocks in signed index space. The compile-time side defaults to 8. Use a
positive power of two, for example `SparseGrid3<float, 4>` or
`SparseGrid3<double, 16>`. `BlockLayout3<Side>` derives the cell count, halo
dimensions and strides. `MapSparse` can convert between different block sides
without resampling. Copies share blocks until a write. The index origin maps
to world zero. All axes use the same positive spacing. Active samples differ
from the constant background, including the clipped interior of a solid.
Read-only traversal requires stable input until the callback returns.

| Header under `voxengine/` | Operations |
| --- | --- |
| `field/ops/sparse.h` | `BooleanMask`, `BooleanSdf`, `MapSparse`, `CombineSparse`, `SampleGrid3`, `ResampleGrid3`, `SphereSdf` |
| `field/ops/pyramid.h` | `GridPyramid3`, `CoarsenGrid3`, `VisitCoarseningTiles3`, `ReduceOctet3` |
| `field/ops/morphology.h` | Binary dilation, erosion, opening, closing and six-connected hole filling. |
| `field/ops/stencil.h` | Gaussian, median and bilateral filters. Local recomputation from changed blocks. |
| `field/ops/scanline.h` | Run boundaries and cumulative-weight convolution. |
| `field/ops/distance.h` | Exact Euclidean distance to the nearest seed on bounded 2D or 3D grids. |
| `field/ops/measure.h` | Occupied volume, exposed face area, centroid and inertia tensor. |
| `levelset/narrow_band.h` | Immutable scalar band with run-length storage of negative interior samples. |
| `io/indexed_grid.h` | Indexed VSG1 reader with a bounded LRU cache. |
| `levelset/redistance.h` | `ReinitializeSdf` builds a truncated distance field from subcell interface seeds. |
| `levelset/motion.h` | `EvolveSdf` for constant speed, `AdvanceLevelSet` for a speed callback and backend. |
| `field/ops/mesh.h` | `ExtractSurface` shares vertices across tetrahedra. `MeshToSdf` uses triangle distances and even/odd ray crossings. |
| `io/sparse_grid.h` | `WriteSparseGrid`, `ReadSparseGrid`, `VisitSparseBlocks`, `ReadSelectedBlocks`. |

Use nearest filtering for labels. Supply the mapping from labels to signed
values with `MapSparse`. Boolean operations require matching spacing. SDFs
use negative values inside and a positive exterior. Use a closed mesh with
finite vertices and no self-intersections. `CheckClosedMesh` checks indices,
triangle area and edge incidence. It does not detect self-intersections.

```cpp
#include <voxengine/field/adapt/sparse_grid.h>
#include <voxengine/field/ops/mesh.h>
#include <voxengine/field/ops/sparse.h>
#include <voxengine/levelset/motion.h>
#include <voxengine/levelset/redistance.h>

using Grid = veng::SparseGrid3<float>;
auto a = veng::SphereSdf<Grid>({0, 0, 0}, 4.25, 1, 3);
auto b = veng::SphereSdf<Grid>({3, 0, 0}, 2.5, 1, 3);
auto cut = veng::BooleanSdf(a, b, veng::SparseBoolean::Difference);
auto step = veng::EvolveSdf(veng::ReinitializeSdf(cut, 3), 0.5, 1);
auto mesh = veng::ExtractSurface(step);
auto field = veng::MeshToSdf<Grid>(mesh, 1, 1.5);
```

Sparse motion uses first-order Godunov upwinding with a Courant limit of
0.45. The callback receives the signed lattice index and elapsed time.
Supply an upper bound on absolute speed. For long runs, split the motion
into intervals short compared with the band width and reinitialize between
them. Resampling, marching, motion and mesh filling expose work limits.

On Windows, configure with `-DVOXENGINE_BUILD_D3D11=ON`, link `veng_d3d11`
and pass a reusable `veng::D3D11NormalMotion` from `<voxengine/gpu/d3d11.h>` to
`AdvanceLevelSet`. This requires hardware feature level 11 and the shader
compiler. Device errors propagate to the caller. The GPU updates float32
tiles. CPU code manages the grid, halos, speed evaluations and transfers.

`EvolveResident` uploads the field and six-neighbor block table once per call.
It alternates two GPU buffers for constant-speed substeps and reads back once.
Positive speeds reserve enough adjacent blocks for the full stencil reach.
The limit is 65,535 blocks including this padding. Use shorter intervals or the
batched backend if the expanded grid exceeds the limit.

### Multiresolution and local edits

Level 0 in `GridPyramid3` is a shared snapshot. Each parent at index i
represents the two children 2i and 2i+1 along each axis, including negative
indices. The default mean conserves the integral of cell averages, up to
roundoff. It uses cell extents anchored at the low index. Point interpolation
uses the sample origin. For non-scalar data pass a reducer that maps eight
values in Z-fast order to one parent, including an all-background group.
`VisitCoarseningTiles3` partitions inclusive bounds into separate input boxes
and corresponding parent block ranges. Its caller controls edge extension.

`ChangedBlocks3` compares block identities in two snapshots, including
deleted blocks. `UpdateStencil3` recomputes affected blocks and their stencil
neighbors. The operator must preserve a constant background. Use the same
operator and parameters that produced the prior result. Snapshot comparison
and copying the block index still scale with the number of blocks. Radius
is in lattice units and ranges from 0 through 32.

`MorphMask3` uses an integer ball and returns a binary mask. `FillHoles3`
uses a bounded inclusive box and fills zero components disconnected from all
box faces. Both require a zero exterior. `MeasureVoxels3` takes an occupancy
predicate and treats each occupied sample as a uniform cube of unit density
centered at its lattice position. Area counts exposed faces including
cavities. Inertia is about the centroid. Empty fields give zero measures.

`EuclideanDistance<2>` and `EuclideanDistance<3>` use a separable squared
distance transform and return physical distances. Input and output are flat
arrays with the last coordinate contiguous. Spacing may differ by axis.
No seeds yields positive infinity. This finite-domain operation needs a
dense output, with a configurable cell limit.

`NarrowBand3` clips a positive-exterior SDF to the requested width. Its
open band uses scalar blocks, while deep negative samples are stored as
Z intervals per XY column. Construction reads the original grid. Single
point queries preserve the interior sign without expansion. Use `Expand`
to materialize a conventional sparse grid for editing or motion.

### Multi-field volumes

VSG1 stores one or more fields in a single file. A topology name groups
fields into one DAG. Use different names for independent trees. Each field owns
its background, metadata, type, codec version and dictionary of unique blocks.
Repeated blocks are shared even when another field splits a leaf.
Fields on the same topology must use the same block side and spacing.
Each independent topology can use its own side. The octree always has eight
child slots, regardless of block size.

```cpp
#include <voxengine/io/vsg1.h>
#include <voxengine/field/ops/mesh.h>
#include <fstream>

veng::SparseGrid3<float> phi(1.f, 0.5);
phi.Set({0,0,0}, -1.f);
veng::SparseGrid3<uint32_t> labels(0, 0.5);
labels.Set({0,0,0}, 7);
veng::SparseGrid3<double, 16> temperature(300., 1.);
temperature.Set({0,0,0}, 800.);

veng::VolumeBuilder3 builder;
builder.AddGrid("shape", "distance", phi, {{"role","levelset"}});
builder.AddGrid("shape", "region", labels);
builder.AddGrid("thermal", "temperature", temperature, {{"unit","K"}});
builder.metadata["name"] = "example";
std::ofstream out("model.vsg", std::ios::binary);
veng::WriteVolume(out, builder.Build());
out.close();
auto volume = veng::OpenVolume(std::make_shared<std::ifstream>("model.vsg", std::ios::binary));
auto field = volume.GetField<float>("distance");
auto mesh = veng::ExtractSurface(field);
auto heat = volume.GetField<double, 16>("temperature");
auto retiled = volume.LoadGrid<double, 4>("temperature");
```

Python exposes the same grouping, metadata and file index. Use `load_field` for
editable float32 grids, or `sample` for point reads. `Volume.load` reads every
payload. `Volume.open` keeps a file open and fetches individual blocks on demand.

```python
from voxengine import SparseField, VolumeBuilder, Volume

b = VolumeBuilder()
b.add_grid("main", "surface", SparseField.sphere((0, 0, 0), 4))
b.add_values("main", "label", "u8", 0, [((0, 0, 0), 7)])
b.add_values("other", "flow", "array[3]<f32>", (0, 0, 0), [((1, 0, 0), (2, 3, 4))], block_side=4)
b.build().save("model.vsg")
v = Volume.open("model.vsg")
assert v.sample("label", (0, 0, 0)) == 7
mesh = v.load_field("surface").to_mesh()
```

### Single-field VSG1 files

`WriteSparseGrid` and Python's `SparseField.save` write a field named `field`
on topology `main`. Repeated blocks share a dictionary entry.
The single-field readers accept any field name and require
exactly one field. With several fields, select one through `Volume3`.
`ReadSparseGrid<Grid>` converts the stored block side to the requested side.
Block visitors, region reads and indexed views use the stored side directly
and require a matching grid type.

Readers use a seekable binary stream. `VisitSparseBlocks<Grid>` validates
each payload before calling the visitor in tree order. `ReadSelectedBlocks`
fetches only matching blocks. The expansion limit counts block occurrences.
`IndexedGrid3<Grid>` borrows the stream and caches decoded blocks by dictionary
ID, so shared leaves reuse one cache entry. Keep the stream alive and stable
until the reader is destroyed.

## Standalone renderer

Enable `VOXENGINE_BUILD_RENDERER` for the `veng_renderer` library and
`voxengine_renderer` executable. The core `veng` target has no graphics
dependencies. The optional renderer requires desktop OpenGL 2.1 compatibility.
CMake uses an existing `glfw` target, then looks for GLFW 3.3+ and falls back
to downloading GLFW 3.4. For offline builds set `FETCHCONTENT_SOURCE_DIR_GLFW`
to the absolute path of a local GLFW source tree.

The [six numerical experiments](../examples/README.md#six-interactive-numerical-experiments)
cover phase change, corrosion, interference, electrostatics, crystal growth
and a local urban flood. The [other examples](../examples/README.md) include live heat conduction
and Level Set solvers, a layered inspection crawler, a viaduct, a heat exchanger,
an editable truss, a gyroid and a large city. They enable the renderer
automatically. [Metropolis](../examples/README.md#explore-a-large-city) uses
its own OpenGL 3.3 viewer to traverse a shared VSG1 octree directly.
Build from the VoxEngine root with Ninja.

```sh
cmake -S . -B build-view -G Ninja -DCMAKE_BUILD_TYPE=Release -DVOXENGINE_BUILD_EXAMPLES=ON -DVOXENGINE_BUILD_TESTS=OFF
cmake --build build-view
build-view/examples/voxengine_metropolis
build-view/examples/voxengine_city_flood --live
build-view/examples/voxengine_crystal_growth --live
build-view/examples/voxengine_heat_sink --live
build-view/examples/voxengine_gyroid --live
build-view/examples/voxengine_mech --compare
build-view/examples/voxengine_mech --save mech.vsg
build-view/src/renderer/voxengine_renderer mech.vsg --field surface --palette
build-view/examples/voxengine_gyroid --save gyroid.vsg
build-view/src/renderer/voxengine_renderer gyroid.vsg --list
build-view/src/renderer/voxengine_renderer gyroid.vsg --compare surface grown --iso 0
build-view/src/renderer/voxengine_renderer gyroid.vsg --field surface --iso 0
build-view/src/renderer/voxengine_renderer gyroid.vsg --field mask --mask
build-view/src/renderer/voxengine_renderer gyroid.vsg --field preview --iso 0
```

In a live solver, use Space to pause, N for a single step and Home to restart.
H changes the heat source and B reverses the gyroid's normal velocity.
See [solver controls and assumptions](../examples/README.md#watch-a-solver-advance).

Run any example without arguments for direct viewing. Use `--check` to verify
the model without opening a window. Left-drag to rotate and scroll to zoom. The standard
renderer and Metropolis also support right-drag to pan. Use R to reset and Escape to close. In Metropolis,
press 4 to see the full map and Enter to visit the selected location.
The standard renderer uses W for wireframe.
In scalar views, V toggles between voxel faces and the isosurface.

Run any of the five comparison examples with `--compare` to see its operation before and after with
a shared camera. For a saved file, use `--compare BEFORE AFTER` in place of
`--field NAME`. Both fields must have matching spacing and world transforms.
Press D to isolate removed (red), added (gold) and relabeled (blue) voxels.
Scalar differences use occupancy at the chosen threshold.

The gyroid's surface and mask share the main topology (side 8). Its lower-resolution
preview has an independent DAG (side 4) and a half-cell translation. The viewer applies
the selected topology's transform to positions and inverse transpose to normals.
The viewer selects the sole field automatically for single-field files.
Choose one interpretation when viewing the file.

| Option | Solid samples |
| --- | --- |
| `--iso LEVEL` | Values strictly below LEVEL, e.g. `--iso 0` for negative-inside data |
| `--mask` | Nonzero samples |
| `--label ID` | Samples equal to the specified integer label |
| `--palette` | Nonzero uint8 labels colored by `palette.rgb8` metadata |

The background must be outside the solid. Scalar selections precede conversion
to a float32 display grid. Palette mode draws exposed voxel faces directly.
Its file metadata contains space-separated six-digit RGB hex colors for labels
1 through 255 in order. Supply a color for every label up to the largest one
used. Zero is empty. The viewer materializes the selected grid and geometry in memory.

For C++, link `veng_renderer` and include `<voxengine/renderer/show.h>`.
Call `veng::renderer::Show(field)` on a negative-inside `SparseGrid3<float>`
or `veng::renderer::Show(mesh)` on a `TriangleMesh3`. For uint8 labels, call
`veng::renderer::ShowLabels(labels, palette)`. Use `Compare(before, after)` or
`CompareLabels(before, after, palette)` in the same namespace for aligned grids.
Each call owns the event
loop on the main thread until the window closes. If the host initializes
GLFW, use `veng::renderer::Show(mesh, {"Preview", false})` and supply compatible
window hints. The previous current context is restored on close.

## Python fields

The experimental Python package supports dense and sparse 3D fields.
From the VoxEngine repository root, use a
Python 3.10+ environment with development headers and a C++17 compiler.
The build uses scikit-build-core, CMake and pybind11. The installed package
has no third-party Python runtime dependencies.

```sh
python -m pip install .
python python/tests/test_fields.py
python python/tests/test_sparse.py
python python/examples/normal_motion.py output
```

### SparseField

```python
from voxengine import SparseField

a = SparseField.sphere((0, 0, 0), 4.25, band=3)
b = SparseField.sphere((3, 0, 0), 2.5, band=3)
cut = a.difference(b).reinitialize(3)
moved = cut.evolve(speed=0.5, duration=1)
mesh = moved.to_mesh()
mesh.check_closed()
rebuilt = SparseField.from_mesh(mesh, spacing=1, band=1.5)
rebuilt.save("cut.vsg")
part = SparseField.load_region("cut.vsg", (-4, -4, -4), (4, 4, 4))
```

`SparseField(background=0, spacing=1)` stores float32. Use `f[x,y,z]`,
`update([(index, value), ...])` and `copy()` for edits and snapshots.
`sample(world)` and `resample(spacing)` accept `filter="linear"` or
`"nearest"`. `visit_blocks(visit)` and `SparseField.scan(path, visit)`
pass an index origin and `block_side ** 3` values per block. The editable Python
grid uses the default side. `SparseField.load` converts the stored block size automatically.
For single-field files, `scan`, `load_region` and `IndexedField` expect the default side. `load_region` retains whole
blocks intersecting the inclusive index box. `load` reads the whole grid.
`evolve` defaults to CPU. Request `backend="d3d11"` explicitly in GPU builds.
`d3d11_device()` returns the hardware name or None for a CPU-only build.

For constant speed, `backend="d3d11_resident"` keeps intermediate steps on the
GPU. The following example uses only CPU operations.

```python
from voxengine import IndexedField, SparseField, distance_transform

mask = SparseField(spacing=0.5)
mask[7, 0, 0] = 1
solid = mask.morphology("dilate").fill_holes((4, -3, -3), (10, 3, 3))
measures = solid.measure()
levels = solid.pyramid(3)
blur = solid.filter("gaussian", radius=1)
edited = solid.copy()
edited[9, 0, 0] = 1
updated, blocks = edited.update_filter(solid, blur, "gaussian", radius=1)
distances = distance_transform([1, 0, 0, 0], (2, 2), spacing=(3, 4))
sdf = SparseField.sphere((0, 0, 0), 10, band=4)
band = sdf.narrow_band(1.5)
sdf.save("sphere.vsg")
with IndexedField("sphere.vsg", cache_blocks=8) as view:
    assert view[0, 0, 0] < 0 and band[0, 0, 0] < 0
```

Use `measure(iso=0)` for negative-inside fields. The default predicate
selects nonzero samples. Mask operations interpret every nonzero value as
occupied. Filters accept `"gaussian"`, `"median"` and `"bilateral"`. Sigma
uses cell units and bilateral range sigma uses field units.

### Dense Field

The [example](../python/examples/normal_motion.py) writes before and after PNG
slices and binary VTK volumes. In ParaView, apply Contour to the point scalar
`phi` at zero. Positive speed grows the outer surface and shrinks the cavity.

```python
from voxengine import Field, write_slice_png, write_vtk

shape = (81, 81, 81)
outer = Field.sphere(shape, center=(20, 20, 20), radius=12, spacing=0.5)
inner = Field.sphere(shape, center=(20, 20, 20), radius=6, spacing=0.5)
shell = outer.difference(inner)
grown = shell.evolve(speed=0.75, duration=2.0)
write_slice_png(grown, "shell.png", z=40, scale=4)
write_vtk(grown, "shell.vtk")
```

- `Field(shape, value=0.0, spacing=1.0)` creates a constant field.
  `Field.from_values(shape, values, spacing=1.0)` copies a flat iterable in
  C order. Both `field[x, y, z]` and the read-only `memoryview(field)` use
  that axis order with z contiguous. Index zero is the origin. Coordinates,
  radii and spacing use the same physical units. Negative indices are invalid.
- `union`, `intersection` and `difference` return new fields on matching grids.
  They combine negative-inside values with min, max and max(a, −b). The
  resulting values need not be exact signed distances.
- `evolve` returns a new field after solving ∂φ/∂t + speed |∇φ| = 0 with
  ENO2 derivatives, Lax–Friedrichs flux, CFL-limited substeps and SSP RK2.
  Boundary stencils repeat the nearest sample. Leave space around the moving
  surface. Dense evolution leaves redistancing to the caller. Each
  field uses eight bytes per sample. During evolution, the input, output and
  two temporary arrays are live together.
- `write_slice_png` shows an XY slice with +y up. Teal denotes the interior,
  blue the exterior and white the zero contour. Scaling uses bilinear
  interpolation. The center slice is the default.

To build from CMake directly, enable `VOXENGINE_BUILD_PYTHON` (off by default)
and set `pybind11_DIR` to the directory containing `pybind11Config.cmake` if
needed. The import root is `<build>/python`. With tests enabled, CTest also
runs the Python suite against the built extension.

## Generic algorithms

| API | Contract |
| --- | --- |
| `TreeReadView<Tree>` | Own an independent root snapshot over shared payloads; read-only access and an explicit mutable fork. |
| `MapTree` | Apply a position-independent block transform, intern changed blocks, and retain unchanged subtrees. |
| `ZipTrees` | Transform aligned pairs of subtrees; callers supply block rules, derived node metadata, and optional pruning. |
| `SelectVoxels` | Inclusive grid bounds, first selected voxel, and geometric occurrence count for a value predicate. Optional uniform-node classification accelerates known uniform regions. |
| `CompareTreeValues` | Complete value differences over aligned domains, including interior cells. Caller-supplied equivalence and sparse fill value; derived headers are excluded. |
| `NeighborhoodSampler` | Owning snapshot, individual grid samples, and 3x3 or 3x3x3 neighborhoods with explicit missing/outside fill. |
| `OperationCache` | Bounded, operation-local memoization; clear-on-capacity eviction and an optional zero-capacity mode. |
| `TreeImporter` | Import one or more roots from a fixed source into a fixed destination arena, preserving shared subtrees and remapping handles. |
| `MappedDagImporter` | Ordered graph import with distinct source/result handles, persistent-reference shortcuts, caller accounting and a bounded or unbounded completed-node cache. |
| `SparseTreeReducer` | Ordered subtree fold caching only reachable handles, with explicit early stopping, error handling and per-node side effects. |
| `MakeExternallyMemoizedTreeReducer` | The same ordered fold with caller-owned summary lookup and completion storage, avoiding a duplicate completed-result map. |
| `MergeBlockChild` / `SplitBlockChild` | Ordered 2:1 block packing/unpacking in 2D or 3D, with explicit value conversion and caller-owned metadata. |
| `SplitGridIndex` | Split a signed grid coordinate into a block index and a nonnegative local offset for a positive width. |
| `FloorDiv` / `CeilDiv` / `AlignDown` / `AlignUp` | Round a quotient or align a signed coordinate to a positive grid width. Unrepresentable aligned coordinates throw. |
| `BlockRange` | Map a half-open cell interval to the smallest covering half-open block interval. Empty input stays empty. Reversed bounds throw. |
| `MortonEncode` / `MortonDecode` | Interleave unsigned coordinates into a 64-bit key, with the first axis first. Use up to 32 bits per axis in 2D or 21 in 3D. |
| `DirectedMortonKey` | Bias signed coordinates and reverse selected axes before encoding. The bit count includes the sign bit. Out-of-range inputs throw. |
| `TreeBuildPlan` | Reserve slots before descent. Record leaves, ready handles and child references. Assemble in ascending level order, preserving registration order within a level. Use a single level for postorder registration. The caller publishes the returned root. |
| `EvaluateLeafBatches` | Evaluate independent leaves with a joined scheduler and optional worker-local scratch. Commit in plan order. Evaluation failure skips the current batch. Completed commits are retained. |
| `CopyDenseToTree` | Build a sparse 2D or 3D tree from a root-relative dense window. Supply the background value and leaf and branch builders. Partial blocks are padded and untouched regions share background subtrees. |
| `CopyTreeToDense` | Export a root-relative window to a vector with either the first or last axis fastest. Each early leaf contributes one block. Holes keep their fill value. |
| `CopyTreeRegion` | Copy clipped inclusive grid regions through caller sampling/write policies, visiting spatial occurrences of shared leaves. |
| `TreeStateTraversal` | Enter, descend and assemble policies with per-call frames; ordered children by default or a caller-supplied joined scheduler. |
| `SparseTreePaths` / `PatchTree` | Select existing leaf occurrences by child-index paths and update an append-only fork while reusing untouched subtrees. |
| `RewriteTreePaths` | Lower-level selective traversal with caller-owned context, destination, copy policy and leaf/node callbacks. |
| `PayloadPaths` / `BuildPathTree` | Sparse occurrence prefixes with caller data; ordered fixed-height reconstruction and explicit empty-subtree policy. |
| `BuildUniformChain` | One-shot bottom-up construction over caller-defined compact or owning handles, with explicit parent height. |
| `ConcurrentMemo` | Operation-local in-flight computation sharing, cached successes and retryable failures, without a scheduler dependency. |
| `IntrusiveInterner` | Weak content interning over caller-owned objects, links and lifetime callbacks, with synchronized double-checked lookup. |
| `LinkedResultCache` | Non-owning result entries with stable global/bucket chains, caller-defined keys and clear threshold. |
| `FindLinkedBucketEntry` / `ReindexLinkedBucketChains` / `InsertLinkedBucketEntry` | Shared predecessor-chain mechanics through a layout-independent link view; allocation and ownership remain with the consumer. |

The spatial query APIs require a valid acyclic tree with unit-grid coverage:
each leaf covers `BLOCK_SIZE` grid cells along each axis. Domains have an
int32 origin and an extent exponent up to 32; inclusive results use int64 so
the full signed grid and its exclusive +2^31 endpoint remain representable.
`SpatialSelection::count` counts spatial occurrences, including repeated DAG
subtrees. It saturates at UINT64_MAX with `countOverflow=true` when necessary.
Check `any` before interpreting the bounds or the first coordinate.

Transformation callbacks own value semantics and derived metadata. Headers
are excluded from interning identity and must be functions of payload/children.
Node finalizers run on changed ancestors; unchanged nodes retain their existing
metadata. Pruning returns a handle from the first/result arena. Numerical handle
equality across independent arenas does not imply equal content. The default
pair transform preserves paired sparse holes and rejects unmatched holes or
levels; callers can explicitly override this through the pruning policy.

Memoization is local to fixed source trees, policies and parameters. Its keys
include traversal level; callbacks must not depend on absolute position or
mutable outside context. Persistent cross-operation caches need additional
source ownership and policy/parameter identities supplied by their caller.
Pointers returned by `OperationCache::Find` are invalidated by cache mutation.

`MappedDagImporter` calls its resolution policy before memo lookup; resolved
references bypass both memoization and accounting. Its begin policy runs for
each uncached source before payload access. Completed entries may be cleared
at capacity; active cycle guards are kept separately. A zero capacity disables
completed caching. The importer leaves root publication to its caller. Failure
may leave completed descendants and unreachable output nodes, but active
entries are removed so the operation can retry. Source/result types, hash
functors and all payload/metadata rules come from the consumer.

`SparseTreeReducer` captures immutable arena capacities but allocates its memo
only for completed reachable handles. Child 0 initializes the result and later
children combine left to right, including repeated occurrences of shared
children. `NeverStopTreeReduction` visits all child slots; an explicit stop
policy may end traversal after a completed child. A per-node callback runs
before caching each completed valid handle. Invalid/out-of-range references
use the error policy without caching or callbacks. Failed ancestors are
retryable while completed descendants remain cached; callback side effects
are not rolled back and must tolerate retry. `TakeValues()` transfers the
completed map and is terminal: do not query that reducer again. Neither API
provides concurrent mutation or concurrent calls on the same instance.

An optional reducer shortcut runs before validation and local-cache access.
It can resolve caller summaries or metadata terminals without firing the
completion callback. `MakeExternallyMemoizedTreeReducer` requires explicit
shortcut and completion policies, and retains cycle detection without creating
a second completed-result map. The caller binds the external memo to stable
source data and policies, and owns its insertion and failure behavior. The
existing `MakeSparseTreeReducer` factory retains its template parameter order
and default behavior.

The linked-bucket functions accept an intrusive link view rather than imposing
an entry structure or bucket allocation. The view supplies nullable predecessor links,
a trailing/global head link, entry links and tags. Lookup skips continuation
attachments; reindexing keeps each attachment cohort together while rebuilding
the bucket and global-chain links. Reindexing requires an otherwise empty replacement table containing
the old head. The caller owns aligned allocation, growth thresholds, entry
references, eviction and synchronization; link/hash/equality operations must
not throw. The view and every referenced link must remain stable during a call.

Block repacking uses first-axis-high child bits and last-axis-fastest cell
order. Blocks must not alias. The caller validates child slots, owns allocation
and metadata, and supplies the conversion operation. No tree height or physical
resolution is inferred by these block functions.

`CopyTreeRegion` clips to the source domain, skips sparse holes and does not
allocate an output array. The caller supplies output limits, background values,
conversion and terminal sampling. `RepeatLeafPayload` explicitly repeats a
terminal block over its covered span; it is not an implicit scaling policy.
Bounds are inclusive int64 grid coordinates; normal spatial-domain validity
requirements still apply. Leaf occurrences follow child-index order; cells
within each clipped leaf use last-axis-fastest order. Exceptions may leave
partial writes.

`TreeStateTraversal` complements the memoized neighborhood operation when
applications require different cache insertion/eviction timing or staged plan
construction. Enter returns either a terminal result or a frame for child
descent and postorder assembly. Caches and failure cleanup are caller policies.
Result values must be default-constructible and copyable. States must terminate,
for example through a decreasing checked level. A custom scheduler receives
`(state, frame, count, work, bypass)`. It must visit each slot exactly once
using `work(slot)` or `bypass(slot, value)`, join every task before
returning or throwing, and synchronize shared callback state. This core has no
scheduler dependency and does not publish roots or roll back callback effects.

`TreeReadView` captures an append-only fork and retains storage after the
original owner dies. Existing mutation APIs detach before overwriting shared
payloads. Capturing views, appending to shared arenas, and reading during writes
still require external synchronization. This API does not promise lock-free
publication, concurrent writers, or constant-time capture of topology metadata.

Use `CompareTreeValues` for full-domain comparison.

### Imports and local edits

`TreeImporter` binds its memoization to one source/destination/policy context.
Independent arenas may have equal numeric handles for different payloads.
Default import copies block and node metadata, replacing every child handle;
applications supply callbacks when metadata must be recomputed or leaf values
must be normalized. Missing payloads and cycles are rejected by default. An
explicit callback can override the missing-payload rule.
Neither root changes until the caller publishes the returned handle. Failed
imports may leave appended unreachable data; they do not roll back arenas.

`ImportEvent::Begin` observes a valid uncached import before descending; `Visit`
still observes every attempt. `RewriteTreePaths` also accepts `PayloadPaths` for
consumer data on selected prefixes. Coordinate mapping, terminal data and node
metadata remain caller policies. `BuildPathTree` reconstructs new fixed-height
trees and lets the caller preserve the exact height of an empty subtree.

The concurrent storage helpers do not make arbitrary shared trees safe to mutate.
`ConcurrentMemo` requires fixed source/policy context and acyclic computation
dependencies; values must have nonthrowing copies. It synchronizes duplicate
computation, while callers synchronize arena publication separately. All calls
must finish before destruction. `IntrusiveInterner` does not own or acquire a
reference to a returned canonical object: the caller retains its original
lifetime protocol, losing-candidate release policy and growth thresholds.
`DetachAllAndReleaseBuckets` is terminal and requires quiescence.
`LinkedResultCache` keeps non-owning pointers; its unlocked operations require
external locking. Clear retains bucket allocation and deletes entry wrappers,
leaving caller pointees alive. Application ABI layouts are checked by consumers.

`Storage<T>::MakeReadView()` borrows published slots via a compact page index.
Synchronize capture, keep the storage alive, and leave captured slots immutable.
Appends beyond the captured range can proceed while readers use the view.

## Grid solvers

`solver/pcg.h` solves a symmetric positive definite system from a zero initial
guess. Supply `Apply(r, z)` for preconditioning and `Multiply(p, y)` to write the
matrix product and return its dot product with `p`. Both callbacks must preserve
the vector size. If the initial squared norm underflows or overflows, the solver
rescales the finite right-hand side and returns the solution in the original units.

`solver/multigrid.h` provides both operations for a 3D seven-point stencil.
Number active cells consecutively in x-fast order. Mark holes with negative
indices and store positive face weights only at the lower endpoint. Supply
the complete diagonal including boundary terms. Each hierarchy owns mutable
scratch space, so use separate instances for concurrent solves.

### Local Cartesian solves

The following headers operate on contiguous double-precision fields.
`CartesianGrid(nx, ny, nz, dx)` uses uniform spacing and x-fast indexing.
Use `nz = 1` for planar problems. Applications select a local domain,
populate the arrays and provide coefficients and boundary data. Reuse
one workspace per independent integration. The examples keep display
meshes separate from the numerical state.

| Header under `voxengine/solver` | Public entry points | Contract |
| --- | --- | --- |
| [cartesian.h](../include/voxengine/solver/cartesian.h) | `CartesianGrid`, `SspRk2` | Cell neighbors and two-stage time marching. Fill the entire rate vector at each evaluation. |
| [reaction_diffusion.h](../include/voxengine/solver/reaction_diffusion.h) | `NonlinearDiffusion3`, `CoupledDiffusion3` | Conservative masked fluxes of a caller-defined potential, or two fields coupled through the first rate. |
| [normal_motion.h](../include/voxengine/solver/normal_motion.h) | `EnoNormalMotion3` | Godunov normal motion with ENO2 derivatives and SSP RK2. Positive speed expands a negative-inside region. |
| [wave_equation.h](../include/voxengine/solver/wave_equation.h) | `WaveEquation2` | Scalar displacement and velocity with even reflection, fourth-order spatial differences and RK4. |
| [poisson.h](../include/voxengine/solver/poisson.h) | `SolvePoisson3` | Prescribed sites, zero exterior flux, seven-point stencil and multigrid PCG. Check the returned status and recomputed residual. |
| [shallow_water.h](../include/voxengine/solver/shallow_water.h) | `WaterColumn`, `ShallowWater2` | Flat-bed depth and discharge, reflective walls, limited MUSCL reconstruction, Rusanov flux and SSP RK2. Use the returned time step. |

The explicit operators bound the principal time step. Users of callbacks
must also limit any additional stiffness from sources or reaction terms.
The coupled solver stores all first-field values followed by all second-field
values. The heat budget returned by the masked solver is in cell units.
Multiply by cell volume for a spatial integral. The shallow-water solver
zeros momentum in near-dry cells while retaining their water depth.

See the [experiments](../examples/README.md#six-interactive-numerical-experiments)
and [grid refinement tests](../tests/test_pde_accuracy.cpp).

## Local geometry kernels

`geom/signed_distance2.h` seeds a signed distance field near a marching-squares
contour. Pass inverse cell spacings, the isovalue and the distance limit.
`math/weighted_eikonal.h` updates a point using two finite upwind neighbors.
`geom/polygon2.h` tests half-open loop membership and open-box crossings, and
computes the area of a simple loop clipped to a rectangle.
`geom/marching_cubes.h` computes mean oriented triangle area vectors and
preserves the first vector for caller-defined handling of cancellation.

`math/spectral.h` provides the symmetric 3x3 float QL eigensolve with strict
eigenvalue tie order. `geom/plane_fit.h` uses it for orthogonal point-cloud
plane fitting and returns an unnormalized plane normal. The caller supplies
the vector and arithmetic policies.
Degeneracy, normal orientation and normalization remain caller decisions.
`math/gradient.h` provides two opposing-face gradients over a
3x3x3 float stencil in `z + 3*y + 9*x` order: explicit grouped accumulation and
pairwise accumulation. These intentionally have separate float-rounding
contracts. Compile precise bit-comparison consumers with contraction disabled.
Quantization, table lookup, encoded signs and source-value interpretation stay
outside these kernels.

Sparse edits identify spatial occurrences by a path, never by a source handle
alone. `PatchTree` accepts marks ending exactly at existing leaves, rejects
marks in holes/above/below a leaf and recomputes changed ancestors through the
supplied metadata finalizer. The selection and source must remain immutable
during the call. `RewriteTreePaths` lets applications retain their own coordinate
order, neighborhood construction and untouched-subtree processing. Callers define
world coordinates, label semantics and node metadata.

## Level Set foundation

`TreeFieldView<Block, Node>` captures a root snapshot over a `SpatialTree`.
`api::MakeLevelSet(view, band)` adds sign and band rules while preserving
the shared DAG, scalar bytes, block size and domain.

`GridMetric` holds positive finite numeric spacing. `LevelSetBand` holds an
explicit inclusive scalar-value window and finite far values strictly outside
it. The source's sign convention and outside/missing fill are explicit. This
view does not promise exact signed-distance values, select a cell-centre/world
mapping, generate a spatial narrow band, or certify a valid stencil halo.
Capturing or reading while shared arenas are written requires external
synchronization, and topology metadata capture is not promised to be O(1).

## Numerical kernels

`math/angular_integral.h` integrates a value and a weight over a circular arc
in radians, normalized by a full turn. The value drives adaptive subdivision.
Use `IntegrateAngle<float>` to round each trapezoid term and subtree sum to
float while accumulating the initial intervals in double precision.

`math/rk2.h` implements iterator-based TVD/SSP RK2 stages. The caller supplies
the RHS, timestep, active-value predicate and finalizer. Exact in-place output
is supported; partially overlapping ranges are not. The finalizer runs even
when the active predicate skips an update. Numerical band encodings, clipping,
rounding, constraints, tree scheduling and stopping rules remain in callers.

`math/eno2.h` supplies unit-grid, minmod-limited ENO2 one-sided derivatives
over five scalar samples. Callers classify sample availability, repair encoded
boundary values and select arithmetic rules. Usable, excluded and unordered
samples are distinct; the library does not equate a NaN with an excluded band.
The default arithmetic uses normal scalar operations and `fmin`/`fmax`; an
application can retain instruction-specific precision/NaN rules through a policy.

`math/eikonal.h` supplies the local first-order isotropic upwind solve for
one to three selected axis neighbors. Neighbor eligibility, signed-distance
conventions, old-value clamping, anisotropy, higher-order rules and sweep order
remain external. These are local numeric kernels, not a complete reinitializer.

`math/curvature.h` computes 3D oriented level-set curvature from a gradient
and symmetric Hessian: div(grad(phi)/|grad(phi)|), the sum of principal curvatures.
It accepts six Hessian entries or existing diagonal/mixed derivative arrays.
The scalar type controls numerator/denominator arithmetic; an explicit second
template type controls gradient-length accumulation (for example float/double).
Derivative formation, coordinate spacing, encoded values, narrow-band rules and
zero-gradient regularization remain external. No epsilon or mean-curvature
one-half factor is introduced. Exact replay requires compatible floating-point
compiler settings, including disabled reassociation/FMA contraction.

`tree/view/block_neighborhood.h` samples 2D/3D arrays of shared adjacent blocks without
allocating a dense halo. Coordinates are relative to the central block, block
size is explicit, and missing values are caller-owned. It complements the owning
tree-level `NeighborhoodSampler`; it does not acquire ownership of block pointers.

## Block neighborhoods and tree transforms

`AssembleBlockHalo` returns a 2D or 3D neighborhood with up to one block of
padding. `AssembleBlockHaloInto` fills a caller-owned array from a lookup
that returns a contiguous payload pointer or null for an outside block.
`ForEachHaloBlock` supplies each contributing slot and its signed offset.
Use the piece's `ForEachRow` or `ForEachCell` for strided data, custom reads,
or interleaved components. Source and destination indices use the last axis
as the fastest varying axis. Zero padding visits only the center.

`tree/ops/uniform_subtree.h` builds shared repeated-child chains in a fixed arena.
Height zero is a leaf; a caller-owned ordered key identifies leaf content and
metadata. Leaf creation and internal metadata derivation are policies. Cached
handles require stable arena contents and stable policies. Roots are never
published automatically, and callers synchronize access to the builder/arena.

`tree/ops/tree_multi_transform.h` transforms two or more heterogeneous input trees
into a caller-selected destination arena. Terminal leaf payloads are reused
unchanged while other inputs descend; all-hole tuples remain sparse. The leaf
callback owns the interpretation of nullable blocks. Spatial alignment, block
interpretation and destination/root selection are caller responsibilities.
Tuple caches are scoped to the fixed inputs in one call. A metadata callback
finalizes new internal nodes; an observer can collect traversal statistics.

`tree/ops/tree_reduce.h` provides an ordered, memoized fold over an immutable arena.
Internal results start at child zero and combine the remaining children in
increasing order, without injecting an identity. A shared subtree is computed
once but contributes for every spatial child occurrence. Leaf mapping, combining
and sparse/error handling are caller policies. Arena capacities are captured
at construction; payloads and policy meanings must remain stable while cached.

`tree/view/node_neighborhood.h` provides non-owning 2D/3D windows of node handles and
child-window descent. `kNeighborhoodChildLookups<Dim>[child]` maps each slot
to its parent and child, grouping distinct parents in first-use order.
Slots run last-axis fastest and child bits run most-significant first.
Early leaves and missing internal payloads are explicit policies;
root replication, sparse/outside boundaries and terminal depth are not inferred.
This operates on topology, complementing scalar sampling and dense halo assembly.

`tree/ops/tree_neighborhood_transform.h` memoizes traversal over a caller-defined
neighborhood state. Callers supply pruning, terminal detection, terminal building,
child-state descent and a complete key/hash. Keys must include level or spatial
context when those affect results. Terminal callbacks own payload validation and
leaf-build statistics; the traversal observes visits, cache hits and nonterminal
builds. Metadata is finalized after children. Roots are published by the owner.

`MakeNeighborhoodTransformOperation<State>` exposes the same traversal with an
operation-scoped cache. Repeated `Transform(state, levels)` calls share results
across entry roots. Source arenas captured by policies, destination arena and
referenced policy data must outlive the operation and keep their meanings fixed.
Calls are externally synchronized and non-reentrant. Failed entries are removed
while completed descendants remain available for retry. `TransformTreeNeighborhoods`
remains the one-root wrapper with its original call-scoped cache lifetime.

`tree/ops/tree_refine.h` builds one internal node over caller-generated child blocks
using `BuildRefinedLeaf`. It preserves child order, interning and caller-derived
metadata. It does not choose interpolation, world coordinates, grid spacing,
regions or a new spatial domain, and does not publish the returned root.

Use `SelectVoxels` with a label predicate to filter a grid or supply a
two-input kernel to `ZipTrees` to combine fields.

`tree/ops/tree_import.h` also supports typed unary payload transforms and visit,
cache-hit, leaf and internal-build observers without changing root ownership.
`tree/ops/uniform_subtree.h` supplies cached fixed-payload chains; parallel callers
prebuild their handles on the initiating thread and only read them in workers.

`core/union_find.h` supplies directed union-find. `field/ops/connect.h` provides
predicate-based block labeling and ordered opposite-face cell pairs.
`geom/box_faces.h` provides a spatial box-face index. Local
labeling supports different dimensions and sizes. Union direction, neighbor
stride order and selection predicates are explicit.

`NaryTree::Handle` is the 32-bit `NodeHandle` and `TransientDag::Handle` is the
64-bit `GenHandle` from `<voxengine/tree/data/gen_handle.h>`. Both support
`Invalid()`, `IsValid()`, `GetIndex()`, `GetRaw()`, equality and `std::hash`.
Use handles only with the storage that issued them. `GenHandle::GetGeneration()`
identifies a slot's generation. `IsValid()` checks the invalid sentinel and
`arena.IsLive(handle)` checks that the slot still holds that generation.

`tree/data/transient_dag.h` provides an operation-owned, reference-counted
temporary DAG with configurable payload, arity and payload hash/equality.
Strong references own nodes and their transient children;
persistent child handles are non-owning. Pass boundaries reset weak interning,
without releasing live references. Arenas must outlive all strong references;
copy/move is disabled and access is restricted to the owner thread. Payload
hash/equality policies must be stable and mutually consistent; byte comparison
is not imposed on arbitrary payload types.

`geom/ray_box.h` supplies cube intersection tests with explicit tolerance.
`tree/ops/spatial_query.h` supplies ordered, occurrence-sensitive early-exit tree
queries. The caller provides pruning, terminal work and neighborhood descent.
There is no raw-handle memo: shared subtrees at different positions can have
different query results. The caller defines visibility, tolerances and visit order.

## Additional DAG and field operations

`tree/ops/dag_algorithms.h` distinguishes physical incoming-edge counts from spatial
occurrence counts. `PhysicalReferenceCounts` expands each shared parent once,
counts repeated child slots separately, and saturates at a supplied limit.
`DagHeight` computes structural height from any root, independent of published
depth metadata. Sources must remain immutable for these queries.

`ReachableDagImporter` copies reachable nodes from multiple roots with one shared
remap. Storage, leaf detection, handle type, child access and destination builders
are supplied by the caller. It supports compact integer handles, including a
valid zero handle. It detects cycles and does not publish roots or replace source
storage. Source/destination and policies remain stable for the operation; failed
imports can append unreachable data. Completed descendants remain reusable.

`TreeImporter` has an optional after-import hook, and `UniformSubtreeBuilder` has
an optional after-build hook, for owner-managed side tables. Hooks execute after
interning and before caching; external effects are not rolled back on exceptions.
Policies should be idempotent if the caller retries a failed operation.

`BuildUniformChain(height, makeLeaf, parent)` creates one leaf, then invokes
`parent(child, height)` in ascending height order. It imposes no handle encoding,
arity, cache, metadata or root publication. Assignable owning handles retain
children through their own lifetime protocol; failed callbacks release local
handles normally. Use `UniformSubtreeBuilder` when repeated heights/keys need an
operation-local cache over a compact tree arena.

`field/ops/extend.h` resolves ordered local dependencies for scalar or
vector fields. Boundaries, visited-state behavior, dependency direction/weights,
read/write access, accumulation timing and normalization are caller policies.
Keep, direct-copy and combined updates remain distinct. `WeightedFieldSum`
in `math/weighted_sum.h` provides an ordered component sum without imposing
division thresholds.

`math/gaussian.h` builds an X-major `GaussianKernel2D` with a radial cutoff
in units of sigma. Choose continuous density or a discrete unit sum. Samples
are rounded to float before the double-precision sum.

`api/step.h` supplies directional iterations and `solver/wave.h` computes
geometric wave ranks and groups. `field/ops/walk.h` supplies ordered in-place
cell traversal and `tree/walk/sweep.h` orders child updates.
`MakeOctantOrder` starts at a caller-selected corner. `ForEachOctantWave`
visits groups of 1, 3, 3 and 1 children, in order of increasing distance
from that corner. The caller finishes each wave before returning. Axis order
and reversal are explicit, including 2D and 3D. A directional step finishes its
publication and residual reduction before the next begins. The caller chooses
the solver, active region, cache scope, convergence test, periodic boundaries and
parallel backend. A group callback owns its evaluation/commit barrier; the library
does not assume independent Gauss-Seidel cells can execute concurrently.

`field/ops/sample.h` maps finite sample coordinates to a lattice with an
explicit centre offset, emits ordered multilinear corners/weights, and performs
last-axis-first trilinear interpolation without reassociation. Scalar/vector
value sampling and application payload encoding are external. Coordinates must
have representable int64 lower lattice indices.

`geom/clipped_surface.h` supplies ordered convex-polygon clipping, point and
segment distances, and nearest-point/distance queries for a box clipped by a
normalized plane. Point/surface views and arithmetic are caller-supplied. Box
extent, half-space side, rejection value and numerical lower-bound correction
are explicit. Polygon capacity is bounded; callers must supply adequate capacity.

## Scalar-field operations

`math/hamilton_jacobi.h` provides ordered normal-motion Hamiltonian and
Lax-Friedrichs dissipation kernels, separately callable when neighborhood work
must occur between them. Midpoint rounding and norm precision are explicit.
Sampling, characteristic-coefficient selection, band tests and sign clipping
remain caller policies. `math/arrival_time.h` adds a directional local update returning
both arrival time and the alternate lower value, with explicit far-value and
quadratic-solve policies; it preserves a different contract from the existing
`SolveDirectionalEikonal3`.

`math/time_step.h` provides CFL selection, acceptance and retry through a numeric
policy. The default checks positive finite CFL, effective speed and selected time;
custom policies can define other validation and rounding rules. Retry limits,
stationary tests and acceptance margins are configurable.
`api::AdaptiveStep` in `api/step.h` owns attempt/retry order, retaining the final attempt's
payloads until the caller handles acceptance or termination. Stage construction,
constraints, final commit and failure handling remain caller operations.

`api/map.h` supplies pointwise range transforms. `field/adapt/tree_ops.h`
maps sparse values through the DAG importer. `api/step.h` provides
convergence-controlled field sweeps.
Sparse maps require aligned block dimensions and pure value rules, initialize
leaf metadata by value, accept a node finalizer, and return an unpublished root.
`field/ops/region.h` performs synchronous 2D/3D full-stencil region growth over
caller-owned compact blocks. Source and destination must not alias; label values,
eligibility, halo behavior and growth values are supplied by the caller.

Field dependency traversal accepts an optional per-edge callback immediately
before descent. This keeps validation and partial-update order explicit. Scalar,
vector and combined-field arithmetic may retain different accumulation and
copying policies; these interfaces do not impose a native data representation.
The optional Python package exposes a subset of the field and numerical kernels.

### Worklist traversal

`ReduceDagExternalMemo` accepts either a fixed child array or a lazy
`children(state, slot)` policy. Lazy access happens immediately before the
selected descent and stops with the reduction's continuation policy. Cached
and terminal states never fetch children; new results are stored after their
selected children complete. This preserves short-circuit predicates and
caller-owned cache statistics without preparing unvisited branches.

`VisitLifoTreeStates<Arity>` drains caller-owned pending states. Discovery runs
in slot order, so queued siblings are popped in reverse order. The caller owns
the visited marks, seed validation, worklist capacity and cycle policy. Marks
and pending work survive a policy exception. This supports reachable-storage
compaction without changing record numbering, byte accounting or allocation.

### Ordered traversal and concurrency

`RecursiveTreeDriver::Children::Descend` supports policy-owned joined schedulers
and short-circuit control that cannot be expressed as a fixed child scan. It
borrows the supplied state until the synchronous descent completes. A caller
that schedules concurrent work must synchronize shared policies and join every
child before the parent frame returns or throws. Move-only state and results do
not require copying through the driver.

The two-argument `VisitLifoTreeStates(pending, step)` pops one state before
invoking the caller's step. The step owns child discovery, push order, bounds
checks and post-discovery validation. Returning false stops immediately and
retains remaining work. Exceptions preserve queued states and completed side effects.

### Indexed weighted graph systems

`BuildSelectedIndex` numbers selected entries in input order and checks that the
count fits the signed index type. `AssembleDirichletLaplacian` assembles a weighted
graph Laplacian through entry and RHS callbacks, eliminating fixed-value neighbors
without allocating a matrix. `ScatterIndexedValues` places solved unknowns back
into the full field while retaining unmapped entries.

Neighbor discovery, coefficients, fixed values and diagonal validation belong to
the caller. Assembly preserves discovery order, individual RHS additions and
completed callback effects on failure. Index views and callback inputs must stay
valid for the synchronous operation. The implementation uses only C++17 and the
standard library; it does not select a linear solver or infer physical units.

## Tests

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build --config Debug --parallel
ctest --test-dir build -C Debug --output-on-failure
```

The algorithm tests cover independent arenas with coincident handles, COW and
snapshot lifetime, sparse policies, unchanged subtree sharing, 2D dense-oracle
queries, cross-block neighborhoods, complete interior differences, the global
signed grid, overflow counts, and bounded/disabled cache behavior. Tests use
runtime checks and remain effective in Release builds.

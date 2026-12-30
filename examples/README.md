# VoxEngine examples

Build from the VoxEngine root with CMake and a C++17 compiler. The
[renderer setup](../docs/reference.md#standalone-renderer) covers GLFW and OpenGL.

```sh
cmake -S . -B build-view -G Ninja -DCMAKE_BUILD_TYPE=Release -DVOXENGINE_BUILD_EXAMPLES=ON -DVOXENGINE_BUILD_TESTS=ON
cmake --build build-view
ctest --test-dir build-view -R "voxengine_|test_pde_accuracy" --output-on-failure
cd build-view
examples/voxengine_heat_sink --live
examples/voxengine_gyroid --live
```

## Explore a large city

[Metropolis](metropolis.cpp) has a dedicated OpenGL 3.3 viewer. Run these
commands from the build directory. Only the first two commands write
or read a model on disk.

```sh
examples/voxengine_metropolis --save metropolis.vsg
examples/voxengine_metropolis --open metropolis.vsg
examples/voxengine_metropolis
examples/voxengine_metropolis --check
```

- 1 selects the harbor, 2 the tower at night, 3 the aerial view and 4 the
  entire island. L switches the lighting. R returns to the harbor.
- Left-drag to orbit, right-drag or use WASD to pan and scroll to zoom.
- M opens the map at the current target. Drag the map to place a district
  under the crosshair. Enter or M visits that location. Escape closes the window.

The [generator](city_model.h) combines 32 × 32 lots into 256 × 256 districts
and assembles a single shared octree. The 524,288 × 524,288 × 256 envelope
would take 64 TiB at one byte per cell. Roughly 3.2 trillion cells are occupied,
including water, roads and foundations. Each building has one lobby marker.
Repeated buildings and districts share subtrees, so the file size depends
strongly on repetition.

![Metropolis harbor](../docs/images/metropolis.png)

The [viewer](city_view.h) uploads the child links, district counts and unique
leaf values to integer textures. The [shader](city_shader.h) traverses the
DAG along each ray, skipping empty octants. The map shows the number of
occupied cells divided by district area. Use this example's own `--open`
for the city. Extracting geometry for the whole grid would expand billions
of leaf occurrences.

The headless check writes and reads VSG1 in memory, checks the bridge,
access roads, water and tower, then compares 4,096 packed lookups against
the original field. It reports counts and array sizes without opening a window.

## Watch a solver advance

Space pauses or resumes the solver. N advances one numerical step and pauses.
Home restores the initial conditions and runs again. R resets only the camera.
A slow display delays the next update without advancing simulation time.

### Six interactive numerical experiments

![Interactive numerical experiments](../docs/images/solvers.png)

These examples run with no arguments or with `--live`. Use `--check` for
their headless tests. They use double precision and illustrative grid units.
Changes to a model parameter take effect on subsequent steps.

| Run from the build directory | B toggles | What to watch |
| --- | --- | --- |
| [`examples/voxengine_ice_melt`](ice_melt.cpp) | Heated plate | Turrets and thin walls melt at different rates. |
| [`examples/voxengine_corrosion`](corrosion.cpp) | Protect the right half | The gear web perforates as the high-speed regions recede. |
| [`examples/voxengine_interference`](interference.cpp) | Relative phase of the sources | Watch the center line switch between constructive and destructive interference. |
| [`examples/voxengine_electric_field`](electric_field.cpp) | Electrode polarity | Look at field lines, potential and the residual as the gap changes. |
| [`examples/voxengine_crystal_growth`](crystal_growth.cpp) | Cubic or isotropic kinetics | Six arms grow from a perturbed seed. |
| [`examples/voxengine_city_flood`](city_flood.cpp) | Close or reopen the gate | Follow the wetting front through streets, then check the volume budget. |

Drag to rotate, scroll to zoom and press T for a top view. Space pauses
or resumes, N advances one step, R restores the camera and Home restarts.
Each displayed frame can include several fixed integration steps. The
shallow-water step is adaptive. The electric field solves a static problem
at each pose. After the last step, press Home to restart.

**Ice castle.** On a fixed 66 × 54 × 66 mask, temperature is the sensible
part of enthalpy with a latent interval [0, 1.5]. The boundary exchanges
heat with warm air and a plate. The displayed interface is the 50% melt
isosurface. The volume integrates the remaining solid at each site. Molten
material stays in its cell. There is no drainage, buoyancy or mechanical
collapse. The check verifies a constant-power phase plateau, the effect
of plate heating and the net heat budget.

**Corrosion.** A prescribed spatial susceptibility drives inward normal
motion of an implicit gear on a 94 × 94 × 25 grid. ENO2 upwinding and SSP
RK2 move the zero surface. Orange marks accumulated exposure using the
local unshielded rate times elapsed time. The test checks shielding,
monotone occupancy loss and open columns through the original solid.

**Interference.** Two finite-width sinusoidal sources drive a damped
linear wave on a 156 × 126 reflecting basin. The height is exaggerated for
viewing. Checks cover both symmetric and antisymmetric responses.

**Electric field.** A pair of spherical electrodes is held at opposite
unit potentials on a 49 × 39 × 17 grid with insulating exterior faces.
White curves integrate the in-plane negative gradient on the symmetry
slice. The colors show potential. Each pose checks the full matrix residual
against 1e-10. The test also reverses polarity and checks inversion symmetry
and increased field strength as the gap narrows.

**Crystal.** The phase field p follows a bistable reaction with a Laplacian
and cubic kinetic anisotropy. The drive u diffuses and decreases as p grows.
The check monitors the spatial sum of u + 1.85 p, phase bounds and principal
arm length versus the diagonal. The view reflects a 41³ octant across the
three symmetry planes to display 82³ sites. The symmetry assumption is
specific to this seed and forcing.

**Flood.** The 192 × 160 flat-bed domain contains a reservoir and 24 lots
from the central Metropolis district. It samples the same procedural
footprints at z = 7. Building heights are simplified for visibility. The
levee opens after 12 steps. Dry streets flood under the depth-averaged
shallow-water equations. Walls reflect flow, the outside is closed and a
depth above 0.01 counts as wet. White strokes indicate local velocity.
The check covers an intact levee, impermeable buildings, nonnegative depth
and conservation. This local solve omits terrain slopes, rain and drainage.

Run `ctest --test-dir build-view -R test_pde_accuracy -V` from the source
root for numerical convergence checks. The tests compare solutions at the
same physical time and domain size after halving grid spacing. These are
kernel tests with known solutions. Scene coefficients have no experimental
calibration.

### [Transient heat conduction](heat_sink.cpp)

The finned heat sink starts at 20 °C. Two contact pads under its base are
held against reservoirs at either 20 or 100 °C. The automatic cycle heats
the left pad for 75 steps, the right pad for 75 steps, then cools both for
60 steps. H switches between automatic, off, left and right.

A unit grid and illustrative coefficients define this numerical example.
There is no fluid solve. Each step advances conduction by backward Euler
with a seven-point stencil, ambient loss on exposed faces and contact
exchange on the pads. The field is stored as (T − 20) / 80 in double precision.
Only the display uses 128 color bins. `SolvePcg` uses `Multigrid3` as its
preconditioner. The plot shows log10 of the relative residual at each
iteration of the current time step. The gold line marks the 1e-7 tolerance.
An extra matrix multiply verifies the final norm ||Ax − b|| / ||b||.
The zero-load equilibrium uses the absolute residual.

### [Gyroid normal motion](gyroid.cpp)

The live example reinitializes the implicit sheet to a seven-cell distance
band. It applies first-order Godunov updates with a time step of 0.05 and
unit normal speed. The default run grows for 60 steps and shrinks for 60.
B reverses the speed on the current field. The solver bounds the signed
offset between −0.2 and +3 grid spacings and pauses after 120 steps.
The occupied voxel count and volume ratio are measured from each new field.
Numerical diffusion and merging surfaces can prevent exact recovery of the
initial shape. Use Home for an exact restart.

```sh
examples/voxengine_heat_sink --check
examples/voxengine_gyroid --check-live
```

These checks run without a window and exercise ambient equilibrium, cooling,
mirrored heater placement, residuals, growth, shrinkage, reversal and reset.

## Compare an operation

![Inspection crawler before and after exposing its frame](../docs/images/crawler.png)

Each command opens one window. The input appears on the left and the result
on the right. The camera uses the combined bounds, so position and scale
stay comparable. Drag to rotate, right-drag to pan and scroll to zoom.

| Run from the build directory | Before → after | What to look for |
| --- | --- | --- |
| [`examples/voxengine_mech --compare`](mech.cpp) | `surface` → `cutaway` | Expose the inspection crawler’s frame on the positive X side. The other half keeps its original labels. |
| [`examples/voxengine_viaduct --compare`](viaduct.cpp) | `blank` → `surface` | Subtract four large and eight small openings from two tiers of masonry. |
| [`examples/voxengine_heat_exchanger --compare`](heat_exchanger.cpp) | `tubes` → `surface` | Union two hollow tube banks with twelve perforated fins. Check the centerlines through the bends. |
| [`examples/voxengine_dag_lattice --compare`](dag_lattice.cpp) | `intact` → `surface` | Cut one corner of a shared truss and keep the other 63 cells unchanged. |
| [`examples/voxengine_gyroid --compare`](gyroid.cpp) | `surface` → `grown` | Reinitialize a periodic sheet and advance the level set at unit speed for 1.25 time units. The openings narrow. |

Press **D** to isolate the changed cells. Red marks removals, gold marks
additions and blue marks label changes at occupied positions. Press D again
to restore the pair. Press W for wireframe, R to reset and Esc to close.

The examples reopen the VSG1 data before comparison. They report occupied
voxel counts and the area of exposed voxel faces in grid units squared.
A negative scalar or a nonzero label counts as occupied. A change to a
distance value alone does not count as a change in occupancy.

For the five models below, use `--list` to see the fields, `--field NAME` to inspect one field and
`--save FILE.vsg` to export all of them. Without arguments each example
shows its `surface` field. Use `--check` for the model and measurement
checks without opening a window.

## View individual parts

```sh
examples/voxengine_mech --field frame
examples/voxengine_mech --save mech.vsg
src/renderer/voxengine_renderer mech.vsg --list
src/renderer/voxengine_renderer mech.vsg --compare surface cutaway --palette
examples/voxengine_gyroid --save gyroid.vsg
src/renderer/voxengine_renderer gyroid.vsg --compare surface grown --iso 0
examples/voxengine_gyroid --field preview
src/renderer/voxengine_renderer mech.vsg --field panels --palette
examples/voxengine_heat_exchanger --field tubes
examples/voxengine_dag_lattice --field intact
examples/voxengine_dag_lattice
```

[voxel_parts.h](voxel_parts.h) stamps boxes, lofts, ellipsoids and cylinders
into sparse label grids. The inspection crawler layers panels over its frame,
then adds sensors. After reloading, it verifies this rule for every sample
in each unique leaf. Zero is empty and label 1 selects the first RGB triplet
in the file's `palette.rgb8` metadata. The viewer omits faces between occupied
voxels, including neighbors with different paint.

For the scalar models, use `--iso 0` on the saved surface field. Press V to
switch between the reconstructed surface and exposed voxels.
The Gyroid also has a binary `mask` and a coarser `preview` with its own
transform and block width. The geometry checks test that the extracted meshes are nonempty and closed.

## Measure sharing without expanding the grid

```sh
examples/voxengine_dag_lattice --stress
```

This headless case repeats a truss cell 1,024 times per axis. It edits one
corner, serializes both versions in memory, reopens them and samples the
changed corner and its neighbors. It also checks that untouched branches
still share handles. The edit appends one empty leaf and eleven internal
nodes to the in-memory tree. The model stays compressed throughout.

[demo.h](demo.h) counts spatial occurrences by accumulating subtree counts
once per unique node. In the output, `leaves A -> B` compares spatial
occurrences with unique topology leaves. Dictionary blocks count distinct
payloads per field. The VSG1 byte count is the serialized size. Dense float
bytes describe a hypothetical allocation for one fully expanded field.

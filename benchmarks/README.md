# Standalone benchmarks

Use a Release build from the VoxEngine root. The C++17 executable uses the
standard library and process memory counters. The driver uses Python 3.10+
and the standard library. CTest and Python bindings are optional.

```sh
cmake -S . -B build-bench -G Ninja -DCMAKE_BUILD_TYPE=Release -DVOXENGINE_BUILD_BENCHMARKS=ON -DVOXENGINE_BUILD_TESTS=OFF
cmake --build build-bench --target voxengine_bench
build-bench/benchmarks/voxengine_bench grid 102
python benchmarks/run.py build-bench/benchmarks/voxengine_bench --output smoke.json
python benchmarks/run.py build-bench/benchmarks/voxengine_bench --profile full --repeats 5 --output baseline.json
python benchmarks/run.py build-bench/benchmarks/voxengine_bench --profile full --repeats 5 --baseline baseline.json --output current.json
```

On Windows append `.exe` to the executable path. For Visual Studio use
`--config Release` and the `benchmarks/Release` subdirectory. To include
Direct3D 11, enable `VOXENGINE_BUILD_D3D11` and pass `--gpu` to the driver.
Use `--cases grid porous` for a subset. Pass `--reference-exe <path>` to
alternate the two programs, reversing their order on successive repetitions.

Each sample runs in a fresh process. Elapsed time starts after argument parsing
and includes data generation, computation, verification and destruction of
workload-local objects. The GPU case includes device creation, shader
compilation, transfers and readback. Peak resident memory covers the process
lifetime, including loaded libraries and allocator overhead. GPU memory is
excluded. Compare binaries with matching flags on the same machine.

The JSON contains raw samples, median elapsed milliseconds, maximum peak
resident bytes, item count and a workload checksum. Comparisons reject changes
in the count, checksum, error, iteration count or encoded size. They report
time and memory deltas without a fixed pass threshold. Keep the raw samples
to check scheduler noise and report multiple rounds for small changes.

| Case | Meaning of side N | Item count and check |
| --- | --- | --- |
| grid, porous | N³ cells with full connectivity or perforated layers and anisotropic links | Active unknowns. PCG solves a manufactured system with a positive diagonal shift, maximum solution error below 1e-7. |
| disk, stripes | 8N × 8N image with a circular or repeating oblique boundary | Pixels. Verify the sign of every contour distance. |
| angles | N² full-turn adaptive integrals | Integrals. Check the angular mean of 1 + cos against 1. |
| boolean, resample, redistance | Sphere of radius N/2 + 0.25 at unit spacing | Output active samples. Subtract another sphere, refine to spacing 0.75 or rebuild a 3-unit band. |
| mesh | Same sphere, N ≤ 64 | Active samples after surface extraction and voxelization. Validate edge incidence and signs. |
| raw, rle | N² widely separated default-size blocks, one eighth varying | Samples. Compare every decoded block with the original. Memory includes the source and encoded volume. |
| motion, motion_gpu, motion_resident | Same sphere, four substeps at unit speed | CPU, batched D3D11 and resident D3D11 active samples. Check expansion. The separate GPU test compares entire fields. |
| edt | N³ samples, one seed | Compare the far corner with the analytic Euclidean distance. |
| pyramid | Four levels from a sampled sphere | Coarsest active sample count. Check the integral relative to the exterior. |
| measure, morphology | Thresholded sphere | Count occupied cells, verify volume or dilation. |
| band | Sphere with a 1.5-unit band | Band samples and negative run count. Memory includes the source. |
| filter, incremental | One initial Gaussian filter and eight edits | Full refilter versus incremental update of the same field. Compare checksums and active counts. |

The smoke profile uses N = 12. The full profile includes two or three sizes
per case, up to 102³ dense cells and 192³ perforated cells.
See `FULL` in [run.py](run.py) for exact sizes.

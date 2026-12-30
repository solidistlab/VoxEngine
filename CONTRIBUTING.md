# Working on VoxEngine

Start with a small grid or a reproducible model that illustrates the change.
For a new operation, define the input type, background value, world transform,
boundary behavior and expected output. Keep optional dependencies out of core headers.

## Local tests

Use a C++17 compiler, CMake 3.20+ and Python 3.9+ for the test scripts.
Run these commands from the repository root. On Windows use Developer PowerShell.

```sh
cmake -S . -B build-tests -DCMAKE_BUILD_TYPE=Release -DVOXENGINE_BUILD_TESTS=ON
cmake --build build-tests --config Release --parallel 4
ctest --test-dir build-tests -C Release --output-on-failure
```

The build compiles public headers in isolation. Register new headers and allowed
dependencies in [Modules.json](cmake/Modules.json). Tests check these rules.
Use `ctest --test-dir build-tests -C Release -R sparse --output-on-failure` for a subset.

| CMake option | What it enables |
| --- | --- |
| `VOXENGINE_BUILD_TESTS` | CTest and header checks. On by default for a standalone checkout. |
| `VOXENGINE_INSTALL` | C++ headers and CMake package. On by default for a standalone checkout. |
| `VOXENGINE_BUILD_EXAMPLES` | [Interactive examples](examples/README.md) and headless checks. |
| `VOXENGINE_BUILD_RENDERER` | [GLFW viewer](docs/reference.md#standalone-renderer). The examples enable it automatically. |
| `VOXENGINE_BUILD_BENCHMARKS` | [Timing and memory benchmarks](benchmarks/README.md). |
| `VOXENGINE_BUILD_PYTHON` | [Python bindings](docs/reference.md#python-fields). Requires Python 3.10+, development headers and pybind11 3+. |
| `VOXENGINE_BUILD_D3D11` | Windows compute backend. Requires a Windows SDK and Direct3D 11 for execution. |
| `VOXENGINE_WITH_ZSTD` | Zstandard block compression. Provide a zstd CMake package at build and import time. |

The last six options default to off. When embedding the library with `add_subdirectory`,
tests and installation also default to off. Use a separate build directory for each configuration.

## Release checks

Run `python python/tests/check_wheel.py` with Python 3.10+ and a C++17 toolchain.
The GCC and MSVC jobs build the wheel, check the license files, install it in
a fresh virtual environment without dependencies and run the Python tests.

On Windows, run `./tests/run_d3d11.ps1` in Developer PowerShell after changing
the GPU backend, level-set solver or grid layout. This builds the D3D11 test
and compares hardware results with the CPU implementation. A missing device
fails the test. The hosted MSVC job uses `-BuildOnly` to check compilation
and linking without requiring a GPU.

The [native dependency check](.github/workflows/native-dependencies.yml) compares
the latest stable GLFW and Zstandard releases against the last reviewed tags
on Mondays at 05:23 UTC and on manual dispatch. A mismatch fails that check.
Review the upstream changes, licenses and compatibility before updating the
`reviewed` tags. These tags track upstream releases independently of the
installed packages and the pinned GLFW fallback. CI prints the versions
selected by CMake during configuration.

## Licensing contributions

Unless you explicitly state otherwise, contributions intentionally submitted for
inclusion in VoxEngine are licensed under [Apache-2.0](LICENSE), as described in
Section 5. Any separate contribution agreement still applies.

Submit only work you have the right to contribute. For third-party code or assets,
document their origin, keep the applicable notices and update
[third-party notices](THIRD_PARTY_NOTICES.md).

## Review checklist

- Include a reproducer or a focused test. Check empty inputs, edge blocks and shared branches where relevant.
- For numerical changes, compare with an analytic result or a refined reference and explain the tolerance.
- For performance changes, report the build, workload, repetitions, runtime and peak memory.
- Keep [the reference](docs/reference.md) and examples aligned with the implementation.
- Use synthetic data in tests. Omit personal paths, credentials and generated build products.

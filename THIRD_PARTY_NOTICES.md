# Third-party notices

[Apache-2.0](LICENSE) covers VoxEngine's own work. See [NOTICE](NOTICE) for
project attribution. The default C++ core uses the standard library. Each optional
dependency below retains its own license.

| Component | Used by | License text |
| --- | --- | --- |
| [GLFW](https://github.com/glfw/glfw) | Viewer and interactive examples. The source fallback uses GLFW 3.4. | [zlib/libpng](docs/licenses/GLFW.txt) |
| [Zstandard](https://github.com/facebook/zstd) | Optional VSG1 compression. | [BSD 3-Clause](docs/licenses/Zstandard.txt) |
| [pybind11](https://github.com/pybind/pybind11) | Python bindings. | [BSD 3-Clause](docs/licenses/pybind11.txt) |

OpenGL and Direct3D use the platform's graphics libraries. Python wheel builds use
scikit-build-core. Check the notices for the exact dependency versions and linked
libraries included in each binary distribution.

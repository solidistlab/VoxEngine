# VoxEngine

[English](README.md) · [示例](examples/README.md) · [C++ 与 Python 参考](docs/reference.md) · [性能与内存基准](benchmarks/README.md) · [Apache-2.0](LICENSE)

VoxEngine 是一个 C++17 稀疏体素引擎，支持实体建模、局部编辑和数值求解。
你可以用有符号距离场表示实体，执行布尔切削，提取三角网格，再将标签、距离和温度保存到同一个文件。
多个字段可以共享一棵树，也可以各自使用独立拓扑。

![体素城市的港口、桥梁和建筑群](docs/images/metropolis.png)

[Metropolis](examples/README.md#explore-a-large-city) 的空间范围是 **524,288 × 524,288 × 256** 个体素。
如果每个位置都分配一个字节，稠密存储需要 64 TiB。示例把重复的建筑和街区存成共享子树，渲染时直接遍历有向无环图（DAG）。
这个程序生成的场景中，12,041,462,584 个空间叶块只对应 5,619 个唯一叶块，VSG1 文件约为 30.1 MiB。
这个结果依赖于模型中大量重复的结构，可用 `voxengine_metropolis --check` 复现。

## 从一次布尔切削开始

有符号距离场在实体内部取负值。从大球中减去与它相交的小球，会在表面形成凹槽。
`ExtractSurface` 将零等值面转成三角网格。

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

核心库只需要头文件和 C++ 标准库。准备 C++17 编译器和 CMake 3.20+，
在 Linux 终端或 Visual Studio 开发者 PowerShell 中，从仓库根目录运行[完整示例](tests/package/main.cpp)。

```sh
cmake -S . -B build -DVOXENGINE_BUILD_TESTS=OFF
cmake --install build --prefix "$PWD/local"
cmake -S tests/package -B build/carve -DCMAKE_PREFIX_PATH="$PWD/local"
cmake --build build/carve --config Release
ctest --test-dir build/carve -C Release --output-on-failure
```

已有 CMake 项目可以这样链接已安装的库，`my_app` 是你的构建目标。

```cmake
find_package(VoxEngine CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE VoxEngine::VoxEngine)
```

直接引入源码时，将 `find_package` 换成 `add_subdirectory(path/to/voxengine)` 即可，链接目标相同。
CMake 安装包提供核心库和可选的 Zstandard 支持。查看器、Python 模块和 D3D11 后端可从源码构建。

## 看看引擎如何工作

![六足巡检机器人，左侧展示完整外壳，右侧展示局部剖切](docs/images/crawler.png)

[巡检机器人](examples/mech.cpp) 的五个字段共用一个拓扑。右图将一侧外壳和传感器覆盖的体素恢复为机架层的值。
按 **D** 可以高亮变化的体素。

```sh
cmake -S . -B build-view -G Ninja -DCMAKE_BUILD_TYPE=Release -DVOXENGINE_BUILD_EXAMPLES=ON -DVOXENGINE_BUILD_TESTS=OFF
cmake --build build-view --parallel 4
build-view/examples/voxengine_mech --compare
build-view/examples/voxengine_metropolis --check
build-view/examples/voxengine_gyroid --live
```

以上命令使用 Ninja。交互示例依赖桌面 OpenGL 和 GLFW 3.3+，CMake 可以自动下载 GLFW 3.4。
离线构建见[渲染器配置](docs/reference.md#standalone-renderer)。`--check` 无需打开窗口。

![融冰、腐蚀、波干涉、电势、晶体生长和城市内涝的实时求解画面](docs/images/solvers.png)

[13 个示例](examples/README.md)中有 8 个支持交互求解。按 **空格** 暂停，按 **N** 单步推进，按 **Home** 恢复初始条件。
[网格加密测试](tests/test_pde_accuracy.cpp)展示了如何检查数值精度。

## 按任务阅读

| 任务 | 入口 |
| --- | --- |
| 定义体素类型和叶块大小 | [稀疏网格](docs/reference.md#sparse-grids) |
| 局部编辑重复结构 | [DAG 桁架](examples/README.md#measure-sharing-without-expanding-the-grid) |
| 网格与体素互转、曲面演化和数值求解 | [稀疏场运算](docs/reference.md#sparse-grids)与[求解器](docs/reference.md#grid-solvers) |
| 在 Python 3.10+ 中使用 | [构建 Python 模块](docs/reference.md#python-fields) |
| 测量时间和峰值内存 | [基准测试方法](benchmarks/README.md) |

VoxEngine 0.1.0 使用 VSG1 格式。后续版本可能调整接口和文件格式。

## 许可证

版权所有 © 2026 [solidistlab](https://github.com/solidistlab)。

VoxEngine 的代码、示例、文档和截图采用 [Apache License 2.0](LICENSE)（`Apache-2.0`）。
你可以将 VoxEngine 集成到商业软件中，也可以分发修改版，无需公开源码。

再分发 VoxEngine 时，请附上许可证和 [NOTICE](NOTICE) 中适用的署名信息。
请在修改过的文件中显著标明改动，并在分发源码时保留相关声明。完整条件见[许可证第 4 条](LICENSE)。

第三方组件沿用[各自的许可证](THIRD_PARTY_NOTICES.md)。

[构建和测试](CONTRIBUTING.md) · [变更记录](CHANGELOG.md) · [安全反馈](SECURITY.md)

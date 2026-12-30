#pragma once

#include <voxengine/field/ops/measure.h>
#include <voxengine/field/ops/mesh.h>
#include <voxengine/io/vsg1.h>
#include <voxengine/renderer/show.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace demo {
using Grid = veng::SparseGrid3<float>;
constexpr float Outside = 2.5f;

inline void Require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

// Negative values represent solid. Clamp the implicit field outside a narrow surface band.
inline float Band(double value) {
  return std::clamp(static_cast<float>(value), -Outside, Outside);
}

// Count spatial occurrences once per unique node, even for the very large truss.
struct Counts {
  uint64_t leaves = 0, nodes = 0;
};
inline void Report(const veng::VolumeTopology3& layout, const std::string& name) {
  const auto& dag = layout.dag;
  std::vector<Counts> counts(dag.NodeStorage().Size());
  const auto subtree = [&](veng::NodeHandle h) -> Counts {
    if (!h.IsValid()) return {};
    return h.IsLeaf() ? Counts{1, 0} : counts.at(h.GetIndex());
  };
  for (uint32_t id = 0; id < counts.size(); ++id) {
    const auto* node = dag.LookupNode(veng::NodeHandle::Internal(id));
    counts[id].nodes = 1;
    for (const auto child : node->Children()) {
      const auto c = subtree(child);
      counts[id].leaves += c.leaves;
      counts[id].nodes += c.nodes;
    }
  }
  const auto total = subtree(dag.GetRoot());
  std::cout << name << "  leaves " << total.leaves << " -> " << dag.GetLeafCount()
            << "  internal nodes " << total.nodes << " -> " << counts.size() << '\n';
}

struct Comparison {
  std::string before, after, operation;
};

template <class GridType, class Occupied>
inline veng::renderer::Options Measure(const GridType& before, const GridType& after, Occupied inside,
                                       veng::renderer::Options options) {
  const auto a = veng::MeasureVoxels3(before, inside);
  const auto b = veng::MeasureVoxels3(after, inside);
  Require(a.cells && b.cells && a.cells != b.cells, "expected occupied voxel count to change");
  std::cout << "  occupied voxels " << a.cells << " -> " << b.cells << "  exposed voxel area "
            << a.area << " -> " << b.area << '\n';
  options.title += "   " + std::to_string(a.cells) + " -> " + std::to_string(b.cells) + " voxels";
  return options;
}

inline void Compare(const veng::Volume3& volume, const Comparison& pair, bool display,
                    const std::string& title) {
  const auto& a = volume.Info(pair.before);
  const auto& b = volume.Info(pair.after);
  const auto& layout = volume.Topology(a.topology);
  const auto& other = volume.Topology(b.topology);
  Require(a.type == b.type && layout.spacing == other.spacing &&
              layout.transform.Data() == other.transform.Data(),
          "unaligned comparison");
  std::cout << pair.operation << "  " << pair.before << " -> " << pair.after << '\n';
  veng::renderer::Options options{title + " / " + pair.operation, true, layout.transform};
  if (a.type == "u8") {
    const auto before = volume.LoadGrid<uint8_t>(pair.before);
    const auto after = volume.LoadGrid<uint8_t>(pair.after);
    options = Measure(before, after, [](uint8_t v) { return v != 0; }, options);
    if (display)
      veng::renderer::CompareLabels(before, after, volume.metadata.at("palette.rgb8"), options);
  } else {
    const auto before = volume.LoadGrid<float>(pair.before);
    const auto after = volume.LoadGrid<float>(pair.after);
    options = Measure(before, after, [](float v) { return v < 0; }, options);
    if (display) veng::renderer::Compare(before, after, options);
  }
}

inline Grid ScalarField(const veng::Volume3& volume, const std::string& name) {
  if (volume.Info(name).type == "f32") return volume.LoadGrid<float>(name);
  return volume.ProjectGrid<uint8_t, Grid>(name, [](uint8_t v) { return v ? -1.f : 1.f; });
}

// Serialize and reopen before viewing or measuring either state.
template <class Build, class Verify>
int Run(int argc, char** argv, const char* title, Build build, Verify verify, const Comparison& pair,
        bool stress = false) try {
  const std::string action = argc > 1 ? argv[1] : "";
  const bool save = argc == 3 && action == "--save";
  const bool check = argc == 2 && action == "--check";
  const bool compare = argc == 2 && action == "--compare";
  const bool list = argc == 2 && action == "--list";
  const bool select = argc == 3 && action == "--field";
  if (argc != 1 && !save && !check && !select && !compare && !list && !stress) {
    std::cout << "Usage: " << argv[0]
              << " [--compare | --list | --field NAME | --check | --save FILE.vsg]\n"
              << pair.operation << ": " << pair.before << " -> " << pair.after << '\n';
    return argc == 2 && action == "--help" ? 0 : 2;
  }
  std::stringstream file;
  veng::WriteVolume(file, build());
  const auto length = file.tellp();
  auto volume = veng::ReadVolume(file);
  std::cout << title << "  VSG1 " << length << " bytes\n";
  for (const auto& name : volume.TopologyNames()) Report(volume.Topology(name), name);
  const auto fields = volume.FieldNames();
  for (const auto& name : fields)
    std::cout << "  " << name << "  " << volume.Info(name).blockCount << " dictionary blocks\n";
  verify(volume);
  if (stress || list) return 0;
  if (compare || check) Compare(volume, pair, compare, title);
  if (compare) return 0;
  if (save) {
    std::ofstream out(argv[2], std::ios::binary);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    file.seekg(0);
    out << file.rdbuf();
    out.close();
  } else if (check) {
    for (const auto& name : fields) {
      if (volume.Info(name).type == "u8" && volume.metadata.count("palette.rgb8")) continue;
      const auto mesh = veng::ExtractSurface(ScalarField(volume, name));
      Require(!mesh.faces.empty(), "empty surface");
      veng::CheckClosedMesh(mesh);
      std::cout << "  " << name << "  closed mesh, " << mesh.faces.size() << " triangles\n";
    }
  } else {
    const std::string name = select ? argv[2] : "surface";
    if (std::find(fields.begin(), fields.end(), name) == fields.end())
      throw std::invalid_argument("Unknown field: " + name + ". Use --list to see available fields.");
    const auto& layout = volume.Topology(volume.Info(name).topology);
    const veng::renderer::Options options{std::string(title) + " / " + name, true, layout.transform};
    if (volume.Info(name).type == "u8" && volume.metadata.count("palette.rgb8"))
      veng::renderer::ShowLabels(volume.LoadGrid<uint8_t>(name), volume.metadata.at("palette.rgb8"),
                                 options);
    else
      veng::renderer::Show(ScalarField(volume, name), options);
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
}  // namespace demo

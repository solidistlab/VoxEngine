#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl/filesystem.h>

#include <voxengine/io/vsg1.h>
#include <filesystem>
#include <fstream>

namespace py = pybind11;
using namespace pybind11::literals;

namespace {
using namespace veng;
using Path = std::filesystem::path;
struct Volume {
  Volume3 data;
  Path source;
};

template <class T>
void AddValues(VolumeBuilder3& builder, const std::string& topology, const std::string& name,
               py::object background, py::iterable values, double spacing, VolumeMetadata tags,
               uint32_t side) {
  SparseGrid3<T> grid(background.cast<T>(), spacing);
  for (auto value : values) {
    auto pair = py::cast<std::pair<Coord3i, T>>(value);
    grid.Set(pair.first, pair.second);
  }
  builder.AddReblockedGrid(topology, name, grid, side, std::move(tags));
}

py::object Sample(const Volume& v, const std::string& name, Coord3i p) {
  const auto& type = v.data.Info(name).type;
  const auto get = [&](auto value) { return py::cast(v.data.Sample<decltype(value)>(name, p)); };
  if (type == "f32") return get(float{});
  if (type == "f64") return get(double{});
  if (type == "i32") return get(int32_t{});
  if (type == "u32") return get(uint32_t{});
  if (type == "u8") return get(uint8_t{});
  if (type == "bool") return get(false);
  if (type == "array[3]<f32>") return get(Coord3f{});
  throw py::type_error("unsupported Python field type: " + type);
}
}  // namespace

void BindVolume(py::module_& m) {
  using namespace veng;
  py::class_<VolumeBuilder3>(m, "VolumeBuilder")
      .def(py::init<>())
      .def_readwrite("metadata", &VolumeBuilder3::metadata)
      .def(
          "set_transform",
          [](VolumeBuilder3& b, const std::string& name, const Affine3::Matrix& matrix) {
            b.SetTransform(name, Affine3(matrix));
          },
          "topology"_a, "matrix"_a)
      .def("set_topology_metadata", &VolumeBuilder3::SetTopologyMetadata)
      .def(
          "add_grid",
          [](VolumeBuilder3& b, const std::string& topology, const std::string& name,
             const SparseGrid3<float>& grid, VolumeMetadata tags,
             uint32_t side) { b.AddReblockedGrid(topology, name, grid, side, std::move(tags)); },
          "topology"_a, "name"_a, "grid"_a, "metadata"_a = VolumeMetadata{},
          "block_side"_a = DefaultBlockSide)
      .def(
          "add_values",
          [](VolumeBuilder3& b, const std::string& topology, const std::string& name,
             const std::string& type, py::object outside, py::iterable values, double spacing,
             VolumeMetadata tags, uint32_t side) {
            const auto add = [&](auto example) {
              AddValues<decltype(example)>(b, topology, name, outside, values, spacing,
                                           std::move(tags), side);
            };
            if (type == "f32")
              add(float{});
            else if (type == "f64")
              add(double{});
            else if (type == "i32")
              add(int32_t{});
            else if (type == "u32")
              add(uint32_t{});
            else if (type == "u8")
              add(uint8_t{});
            else if (type == "bool")
              add(false);
            else if (type == "array[3]<f32>")
              add(Coord3f{});
            else
              throw py::type_error("unsupported Python field type: " + type);
          },
          "topology"_a, "name"_a, "type"_a, "background"_a, "items"_a, "spacing"_a = 1.,
          "metadata"_a = VolumeMetadata{}, "block_side"_a = DefaultBlockSide)
      .def("build", [](const VolumeBuilder3& b) { return Volume{b.Build(), {}}; });
  py::class_<Volume>(m, "Volume")
      .def_static(
          "open",
          [](const Path& path) {
            auto source = std::filesystem::canonical(path);
            return Volume{OpenVolume(std::make_shared<std::ifstream>(source, std::ios::binary)),
                          source};
          },
          "path"_a)
      .def_static(
          "load",
          [](const Path& path) {
            std::ifstream in(path, std::ios::binary);
            return Volume{ReadVolume(in), {}};
          },
          "path"_a)
      .def(
          "save",
          [](const Volume& v, const Path& path) {
            if (!v.source.empty() && std::filesystem::exists(path) &&
                std::filesystem::equivalent(v.source, path))
              throw py::value_error("cannot overwrite an open volume, use Volume.load first");
            std::ofstream out(path, std::ios::binary);
            out.exceptions(std::ios::badbit | std::ios::failbit);
            WriteVolume(out, v.data);
            out.close();
          },
          "path"_a)
      .def_property_readonly("metadata", [](const Volume& v) { return v.data.metadata; })
      .def_property_readonly("fields", [](const Volume& v) { return v.data.FieldNames(); })
      .def_property_readonly("topologies", [](const Volume& v) { return v.data.TopologyNames(); })
      .def("field_info",
           [](const Volume& v, const std::string& name) {
             const auto& f = v.data.Info(name);
             return py::dict("topology"_a = f.topology, "type"_a = f.type, "version"_a = f.version,
                             "metadata"_a = f.metadata, "blocks"_a = f.blockCount);
           })
      .def("topology_info",
           [](const Volume& v, const std::string& name) {
             const auto& t = v.data.Topology(name);
             return py::dict("spacing"_a = t.spacing, "block_side"_a = t.blockSide,
                             "transform"_a = t.transform.Data(), "metadata"_a = t.metadata,
                             "block_origin"_a = t.blockOrigin, "leaves"_a = t.dag.GetLeafCount(),
                             "nodes"_a = t.dag.NodeStorage().Size());
           })
      .def("index_to_world", [](const Volume& v, const std::string& name,
                                Coord3d p) { return v.data.Topology(name).IndexToWorld(p); })
      .def("world_to_index", [](const Volume& v, const std::string& name,
                                Coord3d p) { return v.data.Topology(name).WorldToIndex(p); })
      .def("sample", &Sample, "name"_a, "index"_a)
      .def(
          "load_field",
          [](const Volume& v, const std::string& name, std::size_t limit) {
            return v.data.LoadGrid<float>(name, limit);
          },
          "name"_a, "max_blocks"_a = 1048576);
}

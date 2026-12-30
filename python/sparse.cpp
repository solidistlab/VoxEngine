#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl/filesystem.h>

#include <voxengine/field/adapt/sparse_grid.h>
#include <voxengine/field/ops/mesh.h>
#include <voxengine/io/sparse_grid.h>
#include <voxengine/levelset/motion.h>
#include <voxengine/levelset/redistance.h>
#ifdef VOXENGINE_PYTHON_D3D11
#include <voxengine/gpu/d3d11.h>
#endif

#include <filesystem>
#include <fstream>
#include <string>

namespace py = pybind11;
using namespace pybind11::literals;
using Grid = veng::SparseGrid3<float>;
using Mesh = veng::TriangleMesh3;
using Path = std::filesystem::path;

namespace {
veng::GridFilter Filter(const std::string& name) {
  if (name == "linear") return veng::GridFilter::Linear;
  if (name == "nearest") return veng::GridFilter::Nearest;
  throw py::value_error("expected linear or nearest");
}
Grid Evolve(Grid grid, double speed, double duration, const std::string& backend) {
  py::gil_scoped_release release;
  if (backend == "cpu") return veng::EvolveSdf(grid, speed, duration);
#ifdef VOXENGINE_PYTHON_D3D11
  if (backend == "d3d11_resident") {
    veng::D3D11NormalMotion device;
    return device.EvolveResident(grid,speed,duration);
  }
  if (backend == "d3d11") {
    veng::D3D11NormalMotion device;
    return veng::AdvanceLevelSet(std::move(grid), [speed](veng::Coord3i,double) {return speed;},
                                 std::abs(speed), duration, device);
  }
#endif
  throw std::invalid_argument("unavailable motion backend: " + backend);
}
}  // namespace

void BindOperations(py::module_&,py::class_<Grid>&);

void BindSparse(py::module_& m) {
  py::class_<Mesh>(m,"TriangleMesh")
    .def(py::init([](std::vector<veng::Coord3d> points,
                     std::vector<std::array<uint32_t,3>> faces) {
      Mesh mesh{std::move(points),std::move(faces)};
      veng::CheckClosedMesh(mesh);
      return mesh;
    }), "vertices"_a, "faces"_a)
    .def_readonly("vertices", &Mesh::vertices)
    .def_readonly("faces", &Mesh::faces)
    .def("check_closed", &veng::CheckClosedMesh);

  py::class_<Grid> sparse(m,"SparseField","Sparse float32 grid. Negative inside, z contiguous.");
  BindOperations(m,sparse);
  sparse
    .def(py::init<float,double>(), "background"_a=0.0f, "spacing"_a=1.0)
    .def_property_readonly("background", &Grid::OutsideValue)
    .def_property_readonly("spacing", &Grid::Spacing)
    .def_property_readonly("active_count", &Grid::ActiveCount)
    .def_property_readonly("block_side", [](const Grid&){ return Grid::Side; })
    .def_property_readonly("block_count", &Grid::BlockCount)
    .def("__getitem__", &Grid::Sample)
    .def("__setitem__", &Grid::Set)
    .def("copy", [](const Grid& grid) { return grid; })
    .def("update", [](Grid& grid, py::iterable pairs) {
      Grid pending = grid;
      for (auto item : pairs) {
        auto pair = py::cast<std::pair<veng::Coord3i,float>>(item);
        pending.Set(pair.first,pair.second);
      }
      grid = std::move(pending);
    }, "items"_a)
    .def("visit_blocks", [](const Grid& grid, py::function visit) {
      auto snapshot = grid;
      snapshot.ForEachBlock([&](auto key, const auto& block) {
        visit(Grid::Origin(key), block.Data());
      });
    }, "visit"_a, "Call visit(origin, flat_values) on each occupied block in Z-fastest order.")
    .def_static("sphere", &veng::SphereSdf<Grid>, "center"_a, "radius"_a, "spacing"_a=1.0,
                "band"_a=4.0, "max_samples"_a=268435456, py::call_guard<py::gil_scoped_release>())
    .def("sample", [](const Grid& grid, veng::Coord3d p, const std::string& mode) {
      return veng::SampleGrid3(grid,p,Filter(mode));
    }, "world"_a, "filter"_a="linear")
    .def("resample", [](Grid grid, double spacing, const std::string& mode, std::size_t limit) {
      const auto filter = Filter(mode);
      py::gil_scoped_release release;
      return veng::ResampleGrid3(grid,spacing,filter,limit);
    }, "spacing"_a, "filter"_a="linear", "max_samples"_a=268435456)
    .def("union", [](const Grid& a, const Grid& b) {
      return veng::BooleanSdf(a,b,veng::SparseBoolean::Union);
    }, "other"_a)
    .def("intersection", [](const Grid& a, const Grid& b) {
      return veng::BooleanSdf(a,b,veng::SparseBoolean::Intersection);
    }, "other"_a)
    .def("difference", [](const Grid& a, const Grid& b) {
      return veng::BooleanSdf(a,b,veng::SparseBoolean::Difference);
    }, "other"_a)
    .def("reinitialize", [](Grid grid, double band, std::size_t limit) {
      py::gil_scoped_release release;
      return veng::ReinitializeSdf(grid,band,limit);
    }, "band"_a, "max_visited"_a=16000000)
    .def("evolve", &Evolve, "speed"_a, "duration"_a, "backend"_a="cpu")
    .def("to_mesh", [](Grid grid, double iso) {
      py::gil_scoped_release release;
      return veng::ExtractSurface(grid,iso);
    }, "iso"_a=0.0)
    .def_static("from_mesh", &veng::MeshToSdf<Grid>, "mesh"_a, "spacing"_a=1.0, "band"_a=4.0,
                "max_visits"_a=268435456, py::call_guard<py::gil_scoped_release>())
    .def("save", [](Grid grid, const Path& path, bool compress) {
      py::gil_scoped_release release;
      std::ofstream out(path,std::ios::binary);
      veng::WriteSparseGrid(out,grid,compress);
      out.close();
      if (!out) throw std::runtime_error("cannot save grid");
    }, "path"_a, "compress"_a=true)
    .def_static("load", [](const Path& path,std::size_t limit) {
      std::ifstream in(path,std::ios::binary);
      return veng::ReadSparseGrid<Grid>(in,limit);
    }, "path"_a, "max_blocks"_a=1048576, py::call_guard<py::gil_scoped_release>())
    .def_static("load_region", [](const Path& path, veng::Coord3i lo, veng::Coord3i hi,
                                  std::size_t limit) {
      for (int i = 0; i < 3; ++i)
        if (lo[i] > hi[i]) throw std::invalid_argument("empty region");
      std::ifstream in(path, std::ios::binary);
      const auto first = Grid::Key(lo), last = Grid::Key(hi);
      return veng::ReadSelectedBlocks<Grid>(in, [&](veng::Coord3i k) {
        for (int i = 0; i < 3; ++i)
          if (k[i] < first[i] || k[i] > last[i]) return false;
        return true;
      }, limit);
    }, "path"_a, "lo"_a, "hi"_a, "max_blocks"_a=1048576,
       "Load whole blocks intersecting the inclusive index box.",
       py::call_guard<py::gil_scoped_release>())
    .def_static("scan", [](const Path& path,py::function visit,std::size_t limit) {
      std::ifstream in(path,std::ios::binary);
      return veng::VisitSparseBlocks<Grid>(in,[&](const Grid&,auto key,const auto& block) {
        visit(Grid::Origin(key),block.Data());
      },limit);
    }, "path"_a, "visit"_a, "max_blocks"_a=1048576,
       "Visit blocks without loading the full field. Return an empty grid with the file metadata.");
#ifdef VOXENGINE_PYTHON_D3D11
  m.def("d3d11_device", [] {return veng::D3D11NormalMotion().DeviceName();});
#else
  m.def("d3d11_device", [] {return py::none();});
#endif
}

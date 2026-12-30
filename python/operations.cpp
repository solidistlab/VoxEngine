#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl/filesystem.h>

#include <voxengine/field/adapt/sparse_grid.h>
#include <voxengine/field/ops/distance.h>
#include <voxengine/field/ops/measure.h>
#include <voxengine/field/ops/morphology.h>
#include <voxengine/field/ops/pyramid.h>
#include <voxengine/io/indexed_grid.h>
#include <voxengine/levelset/narrow_band.h>

#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

namespace py = pybind11;
using namespace pybind11::literals;
using Grid = veng::SparseGrid3<float>;

namespace {
using Mask = veng::SparseGrid3<uint8_t>;
using Band = veng::NarrowBand3<Grid>;
using Release = py::call_guard<py::gil_scoped_release>;

veng::GridFilter3 FilterMethod(const std::string& mode) {
  if (mode=="median") return veng::GridFilter3::Median;
  if (mode=="gaussian") return veng::GridFilter3::Gaussian;
  if (mode=="bilateral") return veng::GridFilter3::Bilateral;
  throw std::invalid_argument("expected gaussian, median or bilateral");
}

Mask Occupancy(const Grid& g) {
  if (g.OutsideValue()!=0) throw std::invalid_argument("mask must have zero background");
  return veng::MapSparse<Mask>(g,[](float v) -> uint8_t {return v!=0;});
}
Grid AsField(const Mask& mask) {
  return veng::MapSparse<Grid>(mask,[](uint8_t v){return float(v);});
}

struct File {
  std::ifstream stream;
  veng::IndexedGrid3<Grid> reader;
  File(const std::filesystem::path& path,std::size_t capacity,std::size_t limit)
    : stream(path,std::ios::binary),reader(stream,capacity,limit) {}
  float Get(veng::Coord3i p) const {
    if (!stream.is_open()) throw std::runtime_error("file is closed");
    return reader.Sample(p);
  }
};
}  // namespace

void BindOperations(py::module_& m,py::class_<Grid>& cls) {
  py::class_<File>(m,"IndexedField")
    .def(py::init<const std::filesystem::path&,std::size_t,std::size_t>(),
         "path"_a,"cache_blocks"_a=64,"max_blocks"_a=1048576)
    .def_property_readonly("block_count",[](const File& f){return f.reader.BlockCount();})
    .def_property_readonly("background",[](const File& f){return f.reader.OutsideValue();})
    .def_property_readonly("spacing",[](const File& f){return f.reader.Spacing();})
    .def_property_readonly("cached_blocks",[](const File& f){return f.reader.CachedBlocks();})
    .def_property_readonly("reads",[](const File& f){return f.reader.Reads();})
    .def("__getitem__",&File::Get)
    .def("close",[](File& f){f.stream.close();})
    .def("__enter__",[](File& f)->File& {return f;},py::return_value_policy::reference_internal)
    .def("__exit__",[](File& f,py::object,py::object,py::object){f.stream.close();});

  py::class_<Band>(m,"NarrowBand")
    .def("__getitem__",&Band::Sample)
    .def_property_readonly("spacing",&Band::Spacing)
    .def_property_readonly("width",&Band::OutsideValue)
    .def_property_readonly("band_samples",&Band::BandSamples)
    .def_property_readonly("band_blocks",&Band::BandBlocks)
    .def_property_readonly("interior_runs",&Band::InteriorRuns)
    .def("expand",&Band::Expand,"max_samples"_a=268435456,Release());

  m.def("distance_transform",[](const std::vector<uint8_t>& seeds,
      const std::vector<std::size_t>& shape,std::vector<double> spacing,std::size_t limit) {
    if (spacing.empty()) spacing.assign(shape.size(),1.);
    if (spacing.size()!=shape.size()) throw std::invalid_argument("spacing rank mismatch");
    if (shape.size()==2)
      return veng::EuclideanDistance<2>(seeds,{shape[0],shape[1]},{spacing[0],spacing[1]},limit);
    if (shape.size()==3)
      return veng::EuclideanDistance<3>(seeds,{shape[0],shape[1],shape[2]},
                                        {spacing[0],spacing[1],spacing[2]},limit);
    throw std::invalid_argument("expected 2D or 3D shape");
  },"seeds"_a,"shape"_a,"spacing"_a=std::vector<double>{},"max_cells"_a=67108864,
     "Flat row-major distances to nonzero samples.",Release());

  cls.def("pyramid",[](Grid g,unsigned levels){
        py::gil_scoped_release release;
        return veng::GridPyramid3(g,levels);
      },"levels"_a)
     .def("narrow_band",[](Grid g,float width){
        py::gil_scoped_release release;
        return Band(g,width);
      },"width"_a)
     .def("morphology",[](Grid g,const std::string& method,int radius,std::size_t limit){
        py::gil_scoped_release release;
        using Op=veng::Morphology;
        const auto op=method=="dilate" ? Op::Dilate : method=="erode" ? Op::Erode :
                      method=="open" ? Op::Open : method=="close" ? Op::Close :
                      throw std::invalid_argument("expected dilate, erode, open or close");
        return AsField(veng::MorphMask3(Occupancy(g),op,radius,limit));
      },"method"_a,"radius"_a=1,"max_blocks"_a=1048576)
     .def("fill_holes",[](Grid g,veng::Coord3i lo,veng::Coord3i hi,std::size_t limit){
        py::gil_scoped_release release;
        return AsField(veng::FillHoles3(Occupancy(g),lo,hi,limit));
      },"lo"_a,"hi"_a,"max_cells"_a=16777216)
     .def("measure",[](Grid g,std::optional<double> iso){
        if (iso && !std::isfinite(*iso)) throw std::invalid_argument("nonfinite isovalue");
        const auto result=[&] {
          py::gil_scoped_release release;
          return veng::MeasureVoxels3(g,[&](float v){return iso ? v<*iso : v!=0;});
        }();
        return py::dict("cells"_a=result.cells,"volume"_a=result.volume,"area"_a=result.area,
                        "centroid"_a=result.centroid,"inertia"_a=result.inertia);
      },"iso"_a=py::none())
     .def("filter",[](Grid g,const std::string& method,int radius,double sigma,double range,
                      std::size_t limit){
        py::gil_scoped_release release;
        return veng::FilterGrid3(g,FilterMethod(method),radius,sigma,range,limit);
      },"method"_a,"radius"_a=1,"sigma"_a=1,"range_sigma"_a=1,"max_blocks"_a=1048576)
     .def("update_filter",[](Grid g,Grid old,Grid previous,const std::string& method,
                             int radius,double sigma,double range,std::size_t limit){
        py::gil_scoped_release release;
        auto touched=veng::UpdateFilterGrid3(previous,g,veng::ChangedBlocks3(old,g),
                                             FilterMethod(method),radius,sigma,range,limit);
        return std::make_pair(std::move(previous),touched.size());
      },"old_input"_a,"old_result"_a,"method"_a,"radius"_a=1,"sigma"_a=1,
         "range_sigma"_a=1,"max_blocks"_a=1048576,
         "Use snapshots with unchanged filter settings. Return (result, processed blocks).");
}

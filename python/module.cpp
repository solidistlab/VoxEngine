#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "field.hpp"

namespace py = pybind11;
using namespace pybind11::literals;
using voxpython::Field;
using voxpython::Index;

namespace {
Field FromValues(Index shape, py::iterable values, double spacing) {
    Field result(shape, 0, spacing);
    auto out = result.values.begin();
    for (auto item : values) {
        if (out == result.values.end()) throw py::value_error("too many values for shape");
        *out++ = voxpython::Finite(py::cast<double>(item));
    }
    if (out != result.values.end()) throw py::value_error("too few values for shape");
    return result;
}
}  // namespace

void BindSparse(py::module_& m);
void BindVolume(py::module_& m);

PYBIND11_MODULE(_native, m) {
  BindSparse(m);
  BindVolume(m);
    using Release = py::call_guard<py::gil_scoped_release>;
    py::class_<Field>(m, "Field", py::buffer_protocol(),
        "Immutable scalar grid indexed by (x, y, z), with z contiguous.")
        .def(py::init<Index, double, double>(), "shape"_a, "value"_a = 0., "spacing"_a = 1.)
        .def_static("from_values", &FromValues, "shape"_a, "values"_a, "spacing"_a = 1.,
                    "Copy a flat iterable of finite values in C order.")
        .def_static("sphere", &Field::Sphere, "shape"_a, "center"_a, "radius"_a,
                    "spacing"_a = 1., Release(),
                    "Signed distance in physical units, negative inside.")
        .def_property_readonly("shape", [](const Field& f) {
            return py::make_tuple(f.shape[0], f.shape[1], f.shape[2]);
        })
        .def_readonly("spacing", &Field::spacing)
        .def("__getitem__", &Field::At)
        .def_buffer([](Field& f) {
            constexpr auto width = static_cast<py::ssize_t>(sizeof(double));
            return py::buffer_info(f.values.data(), f.shape,
                Index{f.shape[1] * f.shape[2] * width, f.shape[2] * width, width}, true);
        })
        .def("union", [](const Field& a, const Field& b) {
            return a.Combine(b, [](double x, double y) { return std::min(x, y); });
        }, "other"_a, Release())
        .def("intersection", [](const Field& a, const Field& b) {
            return a.Combine(b, [](double x, double y) { return std::max(x, y); });
        }, "other"_a, Release())
        .def("difference", [](const Field& a, const Field& b) {
            return a.Combine(b, [](double x, double y) { return std::max(x, -y); });
        }, "other"_a, Release())
        .def("evolve", &Field::Evolve, "speed"_a, "duration"_a, Release(),
             "Advance the zero surface at constant normal speed. Positive expands.");
}

// Vectors between C++ and numpy, for the bindings of the firmware and of the physics.
#pragma once

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <algorithm>
#include <initializer_list>
#include <string>

#include "math3d.hpp"

namespace py = pybind11;

using fw::Quat;
using fw::Vec2;
using fw::Vec3;

using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;

// --- vectors <-> numpy (always copies, so what Python holds never changes behind its back)

inline Array to_array(std::initializer_list<double> values) {
    Array out(static_cast<py::ssize_t>(values.size()));
    std::copy(values.begin(), values.end(), out.mutable_data());
    return out;
}
inline Array to_py(Vec2 v) { return to_array({v.x, v.y}); }
inline Array to_py(Vec3 v) { return to_array({v.x, v.y, v.z}); }
inline Array to_py(Quat q) { return to_array({q.w, q.x, q.y, q.z}); }

inline Array numbers(py::handle value, py::ssize_t count) {
    Array a = Array::ensure(value);
    if (!a) throw py::error_already_set();
    if (a.ndim() != 1 || a.shape(0) != count) throw py::value_error("expected " + std::to_string(count) + " numbers");
    return a;
}
template <class T> T from_py(py::handle value);
template <> inline Vec2 from_py(py::handle value) {
    const Array a = numbers(value, 2);
    return {a.data()[0], a.data()[1]};
}
template <> inline Vec3 from_py(py::handle value) {
    const Array a = numbers(value, 3);
    return {a.data()[0], a.data()[1], a.data()[2]};
}
template <> inline Quat from_py(py::handle value) {
    const Array a = numbers(value, 4);
    return {a.data()[0], a.data()[1], a.data()[2], a.data()[3]};
}
template <> inline double from_py(py::handle value) { return value.cast<double>(); }

// a number out of a config dataclass
inline double number(py::handle o, const char* name) { return o.attr(name).cast<double>(); }

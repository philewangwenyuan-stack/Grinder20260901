#pragma once

#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

namespace expansion {
namespace py = pybind11;
using XY = Eigen::Vector2d;
using Point = Eigen::Vector3d;
using Cloud = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
using Scan = Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>;
using Pose = Eigen::Matrix<double, 3, 4, Eigen::RowMajor>;
constexpr double pi = 3.14159265358979323846;

inline void require(bool ok, const char* reason) {
    if (!ok) throw std::invalid_argument(reason);
}

void bind_matching(py::module&);
void bind_space(py::module&);
}  // namespace expansion

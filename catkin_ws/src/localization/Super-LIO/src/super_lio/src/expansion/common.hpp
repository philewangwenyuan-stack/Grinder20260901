#pragma once

#include <memory>
#include <string>
#include <cstdint>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

namespace expansion {

using XY = Eigen::Vector2d;
using Point = Eigen::Vector3d;
using Cloud = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
using Scan = Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>;
using Pose = Eigen::Matrix<double, 3, 4, Eigen::RowMajor>;
constexpr double pi = 3.14159265358979323846;

inline void require(bool ok, const char* reason) {
    if (!ok) throw std::invalid_argument(reason);
}

using Mask = std::vector<bool>;
struct Stats { double rms=0, overlap=0; };
inline Cloud select(const Cloud& p,const Mask& mask,bool keep=true) {
    require(mask.size()==static_cast<size_t>(p.rows()),"mask_size");
    Cloud q(std::count(mask.begin(),mask.end(),keep),3);
    int n=0;
    for (int i=0;i<p.rows();++i) if (mask[i]==keep) q.row(n++)=p.row(i);
    return q;
}
Cloud world(const Scan&,const Pose&);
Cloud apply(Cloud,const XY&,const Point&);
Pose update_pose(const Pose&,const XY&,const Point&);
Cloud solve(Cloud,const Mask&,const Cloud&);
Scan merge(const std::vector<Scan>&);
}  // namespace expansion

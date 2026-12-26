#include "common.hpp"
#include "lio/base_kinematics.h"
#include "OctVoxMap/tsl/robin_hood.h"
#include <cstdint>
#include <map>

namespace expansion {
namespace {
namespace kin = LI2Sup::base_kinematics;
using Key = std::array<int64_t,3>;
struct VoxelHash {
    size_t operator()(const Key& k) const noexcept {
        return robin_hood::hash_bytes(k.data(),sizeof(int64_t)*3);
    }
};

Cloud world(const Scan& points, const Pose& pose) {
    require(points.allFinite() && pose.allFinite(),"invalid_transform");
    kin::Transform map_imu = kin::Transform::Identity();
    map_imu.matrix().topRows<3>() = pose;
    Cloud result(points.rows(),3);
    for (Eigen::Index i=0; i<points.rows(); ++i)
        result.row(i)=(map_imu*points.row(i).transpose().cast<double>()).transpose();
    return result;
}

kin::Transform correction(const XY& pivot, const Point& step) {
    require(pivot.allFinite() && step.allFinite(), "invalid_correction");
    auto t=kin::fromXyzRpy(Point(step.x(),step.y(),0),Point(0,0,step.z()));
    Point center(pivot.x(),pivot.y(),0);
    t.translation()+=center-t.linear()*center;
    return t;
}

Cloud apply(Cloud points, const XY& pivot, const Point& step) {
    const auto t=correction(pivot,step);
    // Rotate about the common local pivot to avoid cancellation at large map offsets.
    for (Eigen::Index i=0; i<points.rows(); ++i) {
        XY p=points.row(i).head<2>().transpose()-pivot;
        points.row(i).head<2>()=(t.linear().topLeftCorner<2,2>()*p+pivot+step.head<2>()).transpose();
    }
    return points;
}

Pose update_pose(const Pose& pose, const XY& pivot, const Point& step) {
    kin::Transform input=kin::Transform::Identity();
    input.matrix().topRows<3>()=pose;
    const auto t=correction(pivot,step);
    Pose updated=(t*input).matrix().topRows<3>();
    updated.topRightCorner<2,1>()=t.linear().topLeftCorner<2,2>()*
        (pose.topRightCorner<2,1>()-pivot)+pivot+step.head<2>();
    return updated;
}

// Solve three independent tridiagonal systems with a common diagonal.
// Variables are only the new poses. No column exists for the parent map.
Cloud solve(Cloud anchors, const std::vector<bool>& fixed, const Cloud& edges) {
    int n=static_cast<int>(anchors.rows());
    require(n>0 && n<=600 && fixed.size()==size_t(n) && fixed.front() && fixed.back(),"unanchored_track");
    require(edges.rows()==n-1 && edges.allFinite() && anchors.allFinite(),"broken_relative_edge");
    std::vector<double> diag(n);
    for (int i=0; i<n; ++i) {
        double weight=fixed[i] ? 9.0 : 0.0;
        diag[i]=weight+(i>0)+(i+1<n);
        anchors.row(i)*=weight;
        if (i+1<n) anchors.row(i)-=edges.row(i);
        if (i>0) {
            anchors.row(i)+=edges.row(i-1);
            diag[i]-=1./diag[i-1];
            anchors.row(i)+=anchors.row(i-1)/diag[i-1];
        }
        require(diag[i]>0,"unanchored_track");
    }
    for (int i=n-1; i>=0; --i) {
        if (i+1<n) anchors.row(i)+=anchors.row(i+1);
        anchors.row(i)/=diag[i];
    }
    require(anchors.allFinite(),"trajectory_drift");
    return anchors;
}

// Use the same half-open 8 cm voxels and first-observation order as the
// original replay, including negative coordinates. Hash collisions compare XYZ.
template<class Row>
Key voxel(const Row& point) {
    using Scalar=typename Row::Scalar;
    Key key{};
    for (int k=0; k<3; ++k) {
        double cell=std::floor(point[k]/Scalar(.08));
        require(std::isfinite(cell) && std::abs(cell)<9e18,"invalid_voxel");
        key[k]=static_cast<int64_t>(cell);
    }
    return key;
}

class Support {
    struct Cell {
        XY first;
        Point sum=Point::Zero();
        int count=0;
        double span=0;
    };
    robin_hood::unordered_flat_map<Key,size_t,VoxelHash> slots_;
    std::vector<Cell> cells_;
public:
    void add(const Cloud& novel, const XY& xy) {
        require(xy.allFinite() && novel.rows()<=8192,"invalid_cloud");
        std::map<Key,int> frame;
        for (int i=0; i<novel.rows(); ++i) frame.emplace(voxel(novel.row(i)),i);
        for (auto& item:frame) {
            auto found=slots_.emplace(item.first,cells_.size());
            if (found.second) {
                require(cells_.size()<200000,"voxel_budget");
                cells_.push_back(Cell{xy});
            }
            Cell& cell=cells_[found.first->second];
            ++cell.count;
            cell.span=std::max(cell.span,(xy-cell.first).norm());
            cell.sum+=novel.row(item.second).transpose();
        }
    }
    Cloud stable() const {
        Cloud result(cells_.size(),3);
        int n=0;
        for (const Cell& cell:cells_) if (cell.count>=3 && cell.span>=.2)
            result.row(n++)=(cell.sum/cell.count).transpose();
        return result.topRows(n);
    }
};

Scan merge(const py::list& parts) {
    require(py::len(parts)>0 && py::len(parts)<=8,"segment_limit");
    robin_hood::unordered_flat_map<Key,int,VoxelHash> seen;
    std::vector<Eigen::Vector3f> output;
    for (auto part:parts) {
        auto points=py::cast<Scan>(part);
        require(points.rows()<=200000,"voxel_budget");
        for (int i=0; i<points.rows(); ++i) {
            if (seen.emplace(voxel(points.row(i)),i).second)
                output.push_back(points.row(i).transpose());
        }
    }
    Scan result(output.size(),3);
    for (size_t i=0; i<output.size(); ++i) result.row(i)=output[i].transpose();
    return result;
}
}  // namespace

PYBIND11_MODULE(_grinder_expansion, m) {
    m.attr("API")=1;
    m.def("world",&world);
    m.def("apply",&apply);
    m.def("update_pose",&update_pose);
    m.def("solve",&solve);
    m.def("merge",&merge);
    py::class_<Support>(m,"Support")
        .def(py::init<>()).def("add",&Support::add).def("stable",&Support::stable);
    bind_matching(m);
    bind_space(m);
}
}  // namespace expansion

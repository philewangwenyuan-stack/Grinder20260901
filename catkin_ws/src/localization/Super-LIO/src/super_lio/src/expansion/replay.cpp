#include "support.hpp"
#include "lio/base_kinematics.h"
#include "OctVoxMap/tsl/robin_hood.h"
#include <cstdint>
#include <map>

namespace expansion {
namespace kin = LI2Sup::base_kinematics;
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

Scan merge(const std::vector<Scan>& parts) {
    require(parts.size()>0 && parts.size()<=8,"segment_limit");
    robin_hood::unordered_flat_map<Key,int,VoxelHash> seen;
    std::vector<Eigen::Vector3f> output;
    for (const auto& points:parts) {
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
}  // namespace expansion

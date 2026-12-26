#include "common.hpp"
#include <queue>
#include <set>
#include <limits>

namespace expansion {
namespace {
// Exact, immutable 3-D index. Approximate voxel neighbours would change the
// 15 cm match threshold and the competing-translation rejection test.
class Index {
    using Hit = std::pair<double, int>;
    Cloud points_;
    std::vector<int> ids_;

    void build(int lo, int hi, int axis) {
        if (hi - lo <= 16) return;
        const int mid = (lo + hi) / 2;
        std::nth_element(ids_.begin()+lo, ids_.begin()+mid, ids_.begin()+hi,
            [&](int a, int b) { return points_(a,axis) < points_(b,axis); });
        build(lo, mid, (axis+1)%3);
        build(mid, hi, (axis+1)%3);
    }

    template<class Visitor>
    void search(const Point& p, int lo, int hi, int axis, double& limit, Visitor& visit) const {
        if (hi-lo <= 16) {
            for (int i=lo; i<hi; ++i) {
                int id = ids_[i];
                double d = (points_.row(id).transpose()-p).squaredNorm();
                if (d <= limit) visit(Hit(d,id));
            }
            return;
        }
        int mid = (lo+hi)/2;
        double gap = p[axis]-points_(ids_[mid],axis);
        int next = (axis+1)%3;
        if (gap < 0) search(p,lo,mid,next,limit,visit);
        else search(p,mid,hi,next,limit,visit);
        if (gap*gap <= limit) {
            if (gap < 0) search(p,mid,hi,next,limit,visit);
            else search(p,lo,mid,next,limit,visit);
        }
    }

    Hit nearest(const Point& p, double radius) const {
        double limit = radius*radius;
        Hit best(limit,-1);
        auto visit = [&](Hit h) {
            if (h < best) { best=h; limit=h.first; }
        };
        search(p,0,static_cast<int>(ids_.size()),0,limit,visit);
        return best;
    }

public:
    explicit Index(Cloud points) : points_(std::move(points)) {
        require(points_.rows() > 0 && points_.rows() < 1000000000 && points_.allFinite(), "invalid_cloud");
        ids_.resize(points_.rows());
        std::iota(ids_.begin(), ids_.end(), 0);
        build(0,static_cast<int>(ids_.size()),0);
    }

    py::array_t<bool> known(const Cloud& input, double r, bool inclusive) const {
        require(input.allFinite() && r>0 && std::isfinite(r), "invalid_query");
        py::array_t<bool> mask(input.rows());
        auto out = mask.mutable_unchecked<1>();
        const double radius = inclusive ? std::nextafter(r, std::numeric_limits<double>::infinity()) : r;
        for (Eigen::Index i=0; i<input.rows(); ++i) {
            auto h = nearest(input.row(i).transpose(), radius);
            out(i) = h.second>=0 && (inclusive ? std::sqrt(h.first)<=r : std::sqrt(h.first)<r);
        }
        return mask;
    }

    py::tuple match(const Cloud& input, const XY& center, py::dict stats) const {
        require(input.allFinite() && center.allFinite(), "invalid_cloud");
        py::array_t<bool> mask(input.rows());
        auto flags = mask.mutable_unchecked<1>();
        std::vector<std::pair<int,int>> hits;
        std::vector<double> distances;
        double total=0;
        for (Eigen::Index i=0; i<input.rows(); ++i) {
            auto h = nearest(input.row(i).transpose(), .15);
            flags(i) = h.second>=0 && std::sqrt(h.first)<.15;
            if (flags(i)) {
                hits.emplace_back(static_cast<int>(i),h.second);
                distances.push_back(std::sqrt(h.first));
                total+=h.first;
            }
        }
        const size_t n = hits.size();
        double overlap = double(n)/std::max<Eigen::Index>(1,input.rows());
        stats["matches"]=n;
        stats["overlap"]=overlap;
        require(n>=30 && overlap>=.25, "weak_overlap");
        auto sorted=distances;
        std::sort(sorted.begin(),sorted.end());
        double pos=.85*(n-1);
        size_t k=static_cast<size_t>(pos);
        double cut=sorted[k]+(pos-k)*(sorted[k+1]-sorted[k]);
        XY p=XY::Zero(), q=XY::Zero();
        int count=0;
        for (size_t i=0; i<n; ++i) if (distances[i]<=cut) {
            p+=input.row(hits[i].first).head<2>().transpose()-center;
            q+=points_.row(hits[i].second).head<2>().transpose()-center;
            ++count;
        }
        p/=count;
        q/=count;
        Eigen::Matrix2d cov=Eigen::Matrix2d::Zero(), spread=Eigen::Matrix2d::Zero();
        for (size_t i=0; i<n; ++i) if (distances[i]<=cut) {
            XY a=input.row(hits[i].first).head<2>().transpose()-center-p;
            XY b=points_.row(hits[i].second).head<2>().transpose()-center-q;
            cov+=a*b.transpose();
            spread+=a*a.transpose();
        }
        spread/=count-1;
        double width=std::hypot(spread(0,0)-spread(1,1),2*spread(0,1));
        double low=(spread.trace()-width)/2, high=(spread.trace()+width)/2;
        stats["spread"]=std::array<double,2>{low,high};
        stats["rms"]=std::sqrt(total/n);
        require(low>.02 && low>.01*high, "degenerate");
        double yaw=std::atan2(cov(0,1)-cov(1,0),cov.trace());
        XY translation=q-Eigen::Rotation2Dd(yaw)*p;
        require(translation.norm()<.12 && std::abs(yaw)<.04,"large_correction");
        return py::make_tuple(Point(translation.x(),translation.y(),yaw), mask);
    }

    void check_alias(const Cloud& input) const {
        require(input.rows() && input.allFinite(), "invalid_cloud");
        std::vector<Point> sample;
        for (Eigen::Index i=0; i<input.rows() && sample.size()<256; i+=std::max<Eigen::Index>(1,input.rows()/256))
            sample.push_back(input.row(i).transpose());
        auto score = [&](const Point& shift) {
            int hits=0;
            for (const auto& p: sample) if (nearest(p+shift,.1).second>=0) ++hits;
            return hits;
        };
        int reference=score(Point::Zero());
        for (size_t i=0; i<std::min<size_t>(4,sample.size()); ++i) {
            std::priority_queue<Hit> heap;
            double limit=std::numeric_limits<double>::infinity();
            auto visit = [&](Hit h) {
                heap.push(h);
                if (heap.size()>1024) heap.pop();
                if (heap.size()==1024) limit=heap.top().first;
            };
            search(sample[i],0,static_cast<int>(ids_.size()),0,limit,visit);
            std::set<std::pair<double,double>> offsets;
            while (!heap.empty()) {
                Point d=points_.row(heap.top().second).transpose()-sample[i];
                heap.pop();
                if (std::abs(d.z())<.08 && d.head<2>().norm()>.5)
                    offsets.emplace(std::nearbyint(d.x()*10)/10,std::nearbyint(d.y()*10)/10);
            }
            size_t count=0;
            for (auto shift: offsets) {
                if (++count>128) break;
                require(score(Point(shift.first,shift.second,0))<.9*reference,"ambiguous_revisit");
            }
        }
    }
};
}  // namespace

void bind_matching(py::module& m) {
    py::class_<Index>(m,"Index")
        .def(py::init<Cloud>())
        .def("known",&Index::known)
        .def("match",&Index::match)
        .def("check_alias",&Index::check_alias,py::call_guard<py::gil_scoped_release>());
}
}  // namespace expansion

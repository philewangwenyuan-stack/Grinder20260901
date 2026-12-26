#include "common.hpp"
#include <opencv2/imgproc.hpp>
#include <cstdint>
#include <set>
#include <limits>

namespace expansion {
namespace {
using Image = py::array_t<unsigned char, py::array::c_style | py::array::forcecast>;

cv::Mat view(const Image& image, int limit) {
    require(image.ndim()==2 && image.shape(0)>0 && image.shape(1)>0 && image.size()<=limit,
            "grid_budget");
    return cv::Mat(static_cast<int>(image.shape(0)),static_cast<int>(image.shape(1)),
                   CV_8U,const_cast<unsigned char*>(image.data()));
}

py::tuple extend(const Image& src, const Cloud& delta, const Point& origin, double res) {
    const auto old=view(src,64000000);
    require(res>=.001 && res<=1 && origin.allFinite() && delta.rows()>0,"unsupported_grid");
    Eigen::Rotation2Dd inverse(-origin.z());
    int left=0, bottom=0, right=old.cols, top=old.rows;
    std::set<std::pair<int,int>> cells;
    for (int i=0; i<delta.rows(); ++i) {
        XY p=inverse*(delta.row(i).head<2>().transpose()-origin.head<2>())/res;
        require(p.allFinite() && p.cwiseAbs().maxCoeff()<1000000,"grid_bounds");
        int x=static_cast<int>(std::floor(p.x())), y=static_cast<int>(std::floor(p.y()));
        cells.emplace(x,y);
        left=std::min(left,x);
        bottom=std::min(bottom,y);
        right=std::max(right,x+1);
        top=std::max(top,y+1);
    }
    require(int64_t(right-left)*(top-bottom)<=64000000,"grid_budget");
    Image output({top-bottom,right-left});
    auto grid=view(output,64000000);
    grid.setTo(205);
    old.copyTo(grid(cv::Rect(-left,-bottom,old.cols,old.rows)));
    int conflicts=0, added=0;
    for (const auto& cell:cells) {
        int x=cell.first,y=cell.second;
        if (x<0 || y<0 || x>=old.cols || y>=old.rows) {
            grid.at<uchar>(y-bottom,x-left)=0;
            ++added;
        } else if (old.at<uchar>(y,x)>205) ++conflicts;
    }
    // The caller derives YAML storage origin from this integer offset, and
    // re-reads both the original rectangle and its world origin before release.
    return py::make_tuple(output,left,bottom,conflicts,added);
}

struct Ray {
    double length=std::numeric_limits<double>::infinity();
    XY delta=XY::Zero();
};

class Space {
    cv::Mat image_, votes_, floor_, hits_, directions_;
    cv::Rect parent_;
    XY origin_;
    double res_;
    std::vector<double> ground_;
    bool found_=false;
    double z_=0;

    int cell(const XY& relative) const {
        XY uv=relative/res_;
        if (!(uv.x()>=0 && uv.x()<image_.cols && uv.y()>=0 && uv.y()<image_.rows)) return -1;
        return static_cast<int>(uv.y())*image_.cols+static_cast<int>(uv.x());
    }
    bool old(int id) const {
        return parent_.contains(cv::Point(id%image_.cols,id/image_.cols));
    }
    static void vote(uchar& value) {
        if (value<250) ++value;
    }

public:
    Space(const Image& src, int x, int y, int width, int height, const XY& origin, double res)
        : image_(view(src,12000000).clone()), parent_(x,y,width,height), origin_(origin), res_(res) {
        require(res>=.02 && res<=.15 && origin.allFinite() && x>=0 && y>=0 &&
                width>0 && height>0 && width<=image_.cols-x && height<=image_.rows-y,"free_grid_budget");
        votes_=cv::Mat::zeros(image_.size(),CV_8U);
        floor_=cv::Mat::zeros(image_.size(),CV_8U);
        hits_=cv::Mat::zeros(image_.size(),CV_8U);
        directions_=cv::Mat::zeros(image_.size(),CV_16U);
    }

    bool observe(const Point& sensor, const Cloud& world) {
        require(sensor.allFinite() && world.allFinite(),"invalid_cloud");
        std::vector<int> ids(world.rows());
        int taken=0;
        for (int i=0; i<world.rows(); ++i) {
            int id=ids[i]=cell(world.row(i).head<2>().transpose()-origin_);
            double z=world(i,2);
            if (!found_ && id>=0 && taken<100 && old(id) && image_.data[id]>=250 && z<-.1 && z>-2) {
                ground_.push_back(z);
                ++taken;
            }
        }
        if (!found_ && ground_.size()>=90) {
            std::sort(ground_.begin(),ground_.end());
            size_t n=ground_.size();
            z_=(ground_[n/2]+ground_[(n-1)/2])*.5;
            size_t count=std::count_if(ground_.begin(),ground_.end(),
                [&](double z) { return std::abs(z-z_)<.04; });
            found_=count*5>=n*4;
            if (!found_ && n>500) return false;
        }

        std::array<Ray,721> nearest;
        std::vector<int> floor_cells, clear;
        for (int i=0; i<world.rows(); ++i) {
            int id=ids[i];
            if (id<0) continue;
            double z=world(i,2);
            if (found_ && std::abs(z-z_)<=.035) floor_cells.push_back(id);
            if (found_ && std::abs(z-z_)>.065 && z<-.08) hits_.data[id]=1;
            if (z<-.08 || z>.6) continue;
            hits_.data[id]=1;
            XY d=world.row(i).head<2>().transpose()-sensor.head<2>();
            double length=d.norm();
            int bin=360+static_cast<int>(std::floor(std::atan2(d.y(),d.x())*360/pi));
            require(bin>=0 && bin<=720,"invalid_ray");
            auto& ray=nearest[bin];
            if (length<ray.length) { ray.delta=d; ray.length=length; }
        }
        std::sort(floor_cells.begin(),floor_cells.end());
        floor_cells.erase(std::unique(floor_cells.begin(),floor_cells.end()),floor_cells.end());
        for (int id:floor_cells) vote(floor_.data[id]);

        const XY start=sensor.head<2>()-origin_;
        for (const Ray& ray:nearest) {
            if (ray.length<.5 || ray.length>12) continue;
            const XY unit=ray.delta/ray.length;
            for (int k=0; ; ++k) {
                double distance=k*(res_*.5);
                if (distance>=ray.length-2*res_) break;
                int id=cell(start+unit*distance);
                if (id<0 || image_.data[id]<=100 || hits_.data[id]) break;
                if (distance>=.5) clear.push_back(id);
            }
        }
        std::sort(clear.begin(),clear.end());
        clear.erase(std::unique(clear.begin(),clear.end()),clear.end());
        for (int id:clear) {
            vote(votes_.data[id]);
            double angle=std::atan2(start.y()-(id/image_.cols+.5)*res_,
                                    start.x()-(id%image_.cols+.5)*res_);
            int bin=static_cast<int>(std::floor((angle+pi)*8/pi))%16;
            directions_.ptr<uint16_t>()[id] |= static_cast<uint16_t>(1u<<bin);
        }
        return true;
    }

    py::tuple finish() const {
        Image output({image_.rows,image_.cols});
        auto dst=view(output,12000000);
        image_.copyTo(dst);
        if (!found_) return py::make_tuple(output,0);
        cv::Mat veto, candidate=cv::Mat::zeros(image_.size(),CV_8U);
        cv::dilate(hits_,veto,cv::Mat::ones(3,3,CV_8U));
        cv::Mat known=cv::Mat::zeros(image_.size(),CV_8U);
        for (int id=0; id<image_.rows*image_.cols; ++id) {
            if (old(id)) {
                known.data[id]=image_.data[id]>=250;
                continue;
            }
            if (image_.data[id]!=205 || veto.data[id] || floor_.data[id]<2 || votes_.data[id]<4) continue;
            unsigned bits=directions_.ptr<uint16_t>()[id];
            for (int k=2;k<=8;++k)
                if (bits & ((bits>>k)|(bits<<(16-k)))) candidate.data[id]=1;
        }
        cv::Mat padded,distance,labels;
        cv::copyMakeBorder(known|candidate,padded,1,1,1,1,cv::BORDER_CONSTANT,0);
        cv::distanceTransform(padded,distance,cv::DIST_L2,5);
        int radius=static_cast<int>(std::ceil(.6/res_));
        cv::Mat core=distance(cv::Rect(1,1,image_.cols,image_.rows))>radius;
        int count=cv::connectedComponents(core,labels,8,CV_32S);
        std::vector<uchar> anchored(count,0);
        for (int i=0;i<image_.rows*image_.cols;++i)
            if (known.data[i] && core.data[i]) anchored[labels.ptr<int>()[i]]=1;
        for (int i=0;i<image_.rows*image_.cols;++i)
            core.data[i]=anchored[labels.ptr<int>()[i]];
        cv::dilate(core,core,cv::getStructuringElement(cv::MORPH_ELLIPSE,{2*radius+1,2*radius+1}));
        cv::Mat accepted=candidate & core;
        dst.setTo(254,accepted);
        return py::make_tuple(output,cv::countNonZero(accepted));
    }
};
}  // namespace

void bind_space(py::module& m) {
    m.def("extend",&extend);
    py::class_<Space>(m,"Space")
        .def(py::init<const Image&,int,int,int,int,const XY&,double>())
        .def("observe",&Space::observe)
        .def("finish",&Space::finish);
}
}  // namespace expansion

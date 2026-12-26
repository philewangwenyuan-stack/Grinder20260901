#include "segment.hpp"
#include "space.hpp"
#include <opencv2/imgcodecs.hpp>
#include <openssl/evp.h>
#include <yaml-cpp/yaml.h>
namespace expansion {
static string preview(const fs::path& job,const Image& grid,const Image& old,int x,int y){
    cv::Mat compare;
    cv::cvtColor(grid,compare,cv::COLOR_GRAY2BGR);
    compare.setTo(cv::Scalar(225,150,0),grid==0);
    compare.setTo(cv::Scalar(148,217,129),grid==254);
    cv::Mat gray;
    cv::cvtColor(old,gray,cv::COLOR_GRAY2BGR);
    gray.copyTo(compare(cv::Rect(x,y,old.cols,old.rows)),old!=205);
    cv::flip(compare,compare,0);
    for(int size=384;size>=48;size/=2){
        double scale=std::min(1.,double(size)/std::max(grid.rows,grid.cols));
        cv::Mat thumb;
        cv::resize(compare,thumb,{std::max(1,int(grid.cols*scale)),std::max(1,int(grid.rows*scale))},0,0,cv::INTER_AREA);
        std::vector<uchar> png;
        require(cv::imencode(".png",thumb,png),"preview_write");
        if(png.size()>=40000) continue;
        put(job/"compare.png",string(png.begin(),png.end()));
        string b64(4*((png.size()+2)/3)+1,0);
        int n=EVP_EncodeBlock(reinterpret_cast<unsigned char*>(b64.data()),png.data(),png.size());
        require(n>0,"preview_encode");
        b64.resize(n);
        return digest(b64);
    }
    throw std::invalid_argument("preview_budget");
}
J render(const fs::path& job,const fs::path& base,const Scan& added,const std::vector<Segment>& segments,bool freeSpace){
    fs::path bundle=job/"bundle";
    auto metadata=YAML::LoadFile((base/"map.yaml").string());
    auto origin=metadata["origin"];
    double res=metadata["resolution"].as<double>();
    Point o(origin[0].as<double>(),origin[1].as<double>(),origin[2].as<double>());
    require(o.z()==0 && metadata["negate"].as<int>(0)==0,"aligned_grid_requires_review");
    Image old=cv::imread((base/"map.pgm").string(),cv::IMREAD_GRAYSCALE);
    require(!old.empty(),"grid_read");
    cv::flip(old,old,0);
    auto [image,left,bottom,conflicts,occupied]=extend(old,added.cast<double>(),o,res);
    XY start=o.head<2>()+res*XY(left,bottom);
    int cleared=0;
    if(freeSpace){
        Space space(image,-left,-bottom,old.cols,old.rows,start,res);
        bool usable=true;
        for(auto& seg:segments){
            if(!usable) break;
            Pose extrinsic=transform(seg.calibration().at(0));
            for(size_t i=0;i<seg.poses.size();++i){
                auto& pose=seg.poses[i];
                Point sensor=pose.leftCols<3>()*extrinsic.col(3)+pose.col(3);
                if(!space.observe(sensor,world(scan(seg.root,i,seg.frames().at(i)),pose))){usable=false; break;}
            }
        }
        if(usable) std::tie(image,cleared)=space.finish();
    }
    Image roi=image(cv::Rect(-left,-bottom,old.cols,old.rows));
    require(!cv::countNonZero((roi!=old)&(old!=205)),"parent_grid_changed");
    metadata["image"]="map.pgm";
    origin[0]=start.x();
    origin[1]=start.y();
    origin.SetStyle(YAML::EmitterStyle::Flow);
    YAML::Emitter yaml;
    yaml.SetDoublePrecision(17);
    yaml<<metadata;
    require(yaml.good(),"grid_yaml");
    put(bundle/"map.yaml",yaml.c_str());
    Image top;
    cv::flip(image,top,0);
    auto path=bundle/"map.pgm";
    require(cv::imwrite(path.string(),top),"grid_write");
    syncPath(path);
    syncPath(bundle);
    require(cv::norm(cv::imread(path.string(),0),top,cv::NORM_INF)==0,"grid_readback");
    auto saved=YAML::LoadFile((bundle/"map.yaml").string());
    require(saved["origin"][2].as<double>()==0 && saved["resolution"].as<double>()==res &&
        std::abs(saved["origin"][0].as<double>()-left*res-o.x())<1e-8 &&
        std::abs(saved["origin"][1].as<double>()-bottom*res-o.y())<1e-8,"frame_changed");
    return J{{"grid",{{"offset",J::array({-left,-bottom})},{"occupied_added",occupied},{"free_added",cleared},{"conflicts",conflicts}}},
        {"preview",preview(job,image,old,-left,-bottom)},{"yaw",0},{"fixed_frame_verified",true},{"geometry_verified",false}};
}
}  // namespace expansion

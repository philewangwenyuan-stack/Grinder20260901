#include "io.hpp"
#include "matching.hpp"
#include "support.hpp"
#include "space.hpp"
#include "trial.hpp"
#include <iostream>
#include <unistd.h>

using namespace expansion;
namespace {
struct Temporary {
    fs::path path;
    Temporary(){
        string name=(fs::temp_directory_path()/"super-lio-test-XXXXXX").string();
        require(::mkdtemp(name.data())!=nullptr,"temporary_directory");
        path=name;
    }
    ~Temporary(){std::error_code ec;fs::remove_all(path,ec);}
};
void grid(){
    Image old(4,5,CV_8U,cv::Scalar(205));
    old.at<uchar>(0,0)=254;
    old.at<uchar>(1,0)=0;
    Cloud delta(5,3);
    delta<<-.15,-.15,0, .15,.05,0, .05,.05,0, .05,.15,0, .15,.05,0;
    auto [next,left,bottom,conflicts,added]=extend(old,delta,Point::Zero(),.1);
    require(left==-2 && bottom==-2 && conflicts==1 && added==2,"grid_counts");
    require(next.at<uchar>(0,0)==0 && next.at<uchar>(2,3)==0 &&
        next.at<uchar>(2,2)==254 && next.at<uchar>(3,2)==0 && old.at<uchar>(0,1)==205,"fixed_origin");
    Image internal(60,80,CV_8U,cv::Scalar(205));
    internal.colRange(0,30).setTo(254);
    Space space(internal,0,0,80,60,XY::Zero(),.1);
    require(space.finish().second==0,"no_ground");
}
void poses(){
    Cloud anchors=Cloud::Zero(3,3),edges=Cloud::Zero(2,3);
    edges(0,0)=.02;
    edges(1,0)=-.02;
    auto result=solve(anchors,Mask{true,false,true},edges);
    require(std::abs(result(1,0)-.02)<1e-10 && std::abs(result(2,0))<1e-10,"fixed_track");
    Pose pose=Pose::Identity();
    pose.col(3)<<1234,-123,1;
    Scan raw(3,3);
    raw<<1,0,0, 0,1,0, 0,0,1;
    XY pivot(1233,-123);
    Point step(.02,.03,.01);
    require((world(raw,update_pose(pose,pivot,step))-apply(world(raw,pose),pivot,step)).norm()<1e-9,"imu_transform");
    Support support;
    for(double x:{0.,.15,.3}) support.add(raw.cast<double>(),XY(x,0));
    require(support.stable().rows()==3 && merge({raw,raw}).rows()==3,"multi_view");
}
void assets(){
    Temporary tmp;
    fs::path root=tmp.path;
    Scan scan0(100,3);
    for(int i=0;i<100;++i) scan0.row(i)<<float(i%10),float(i/10),.2f;
    auto hash=storeScan(root,0,scan0);
    require(scan(root,0,J{{"sha256",hash}}).isApprox(scan0),"frame_roundtrip");
    bool rejected=false;
    try{scan(root,0,J{{"sha256","changed"}});}catch(const std::invalid_argument&){rejected=true;}
    require(rejected,"accepts_corrupt_scan");
    string header="FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 100\nHEIGHT 1\nPOINTS 100\nDATA binary\n";
    string raw(reinterpret_cast<const char*>(scan0.data()),scan0.size()*sizeof(float));
    fs::path old=root/"old",child=root/"child";
    fs::create_directory(old);
    fs::create_directory(child);
    for(auto key:{"loc_map.pcd","plan_map.pcd"}){
        put(old/key,header+raw);
        Scan extra=scan0;
        extra.col(0).array()+=20;
        pcd(old/key,child/key,extra);
        auto text=bytes(child/key);
        require(text.substr(text.find("DATA binary\n")+12,raw.size())==raw,"parent_rows");
        require(pcd(child/key).rows()==200,"point_count");
    }
    for(auto key:{"map.yaml","map.pgm"}){
        put(old/key,"before");put(child/key,"after");
    }
    string base=revision(old),asset=revision(child);
    fs::rename(old,root/base);
    auto marker=root/"installed.json";
    put(marker,canonical(J{{"base",base},{"operation","trial"},{"trial",true},{"asset",asset}}));
    put(child/"trial-reference.json",canonical(J{{"base",base},{"asset",asset},{"operation","trial"},
        {"marker",marker.string()},{"path",(root/base).string()}}));
    TrialReference trial(child.string());
    require(trial.active() && trial.verify(scan0,Pose::Identity()),"parent_match");
    scan0.col(0).array()+=20;
    require(!trial.verify(scan0,Pose::Identity()),"self_confirmation");
}
}
int main(){
    try { grid(); poses(); assets(); return 0; }
    catch(const std::exception& error){std::cerr<<error.what()<<std::endl;return 1;}
}

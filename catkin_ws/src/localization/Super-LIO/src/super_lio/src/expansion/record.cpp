#include "io.hpp"
#include <ros/ros.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/String.h>
#include <unistd.h>
#include <deque>
#include <chrono>
#include <iostream>
namespace expansion {
using Info=diagnostic_msgs::DiagnosticArray;
using CloudMsg=sensor_msgs::PointCloud2;
static double clockSeconds(){
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
static J values(const diagnostic_msgs::DiagnosticStatus& status){
    J obj=J::object();
    for(const auto& kv:status.values) obj[kv.key]=kv.value;
    return obj;
}
struct Capture {
    struct Pair {Info::ConstPtr info; CloudMsg::ConstPtr cloud; double received;};
    std::deque<Pair> pending;
    J session,current=J::object();
    double heartbeat=0;
    bool started=false;
    string fault;
    bool ready(double now) const {
        return now>=heartbeat && now-heartbeat<=.5 && current.value("state","")=="READY" &&
            current.value("ready","")=="true" && current.value("quality_valid","")=="true" &&
            current.value("map_id","")==session.at("map_id") && current.value("map_revision","")==session.at("map_revision");
    }
    void health(const Info::ConstPtr& msg){
        double now=clockSeconds();
        if(started && !ready(now)) fault="base_lost";
        heartbeat=now;
        current=J::object();
        for(const auto& item:msg->status) if(item.name=="super_lio_localization") current=values(item);
        if(started && !ready(now)) fault="base_lost";
    }
    void pair(const Info::ConstPtr& info,const CloudMsg::ConstPtr& cloud){
        if(!started || !fault.empty()) return;
        if(pending.size()>=8){fault="overload"; return;}
        pending.push_back({info,cloud,clockSeconds()});
        session["peak_queue"]=std::max(session.at("peak_queue").get<size_t>(),pending.size());
    }
    void append(const fs::path& root,bool controlled){
        auto pair=pending.front();
        pending.pop_front();
        const auto& info=*pair.info;
        const auto& msg=*pair.cloud;
        auto count=uint64_t(msg.width)*msg.height;
        require(clockSeconds()-pair.received<.5,"overload");
        require(!info.status.empty() && info.header.frame_id=="lio_imu" && msg.header.frame_id=="lio_imu" &&
            count>=30 && count<=8192 && msg.point_step>=12 && msg.point_step<=256 &&
            msg.width*msg.point_step==msg.row_step && msg.data.size()==count*msg.point_step && !msg.is_bigendian,"invalid_cloud");
        Scan points(count,3);
        for(int k=0;k<3;++k){
            auto name=string(1,"xyz"[k]);
            auto field=std::find_if(msg.fields.begin(),msg.fields.end(),[&](const auto& f){return f.name==name;});
            require(field!=msg.fields.end() && field->datatype==sensor_msgs::PointField::FLOAT32 &&
                field->offset<=msg.point_step-4,"invalid_cloud");
            sensor_msgs::PointCloud2ConstIterator<float> it(msg,name);
            for(int i=0;i<points.rows();++i,++it) points(i,k)=*it;
        }
        J meta=values(info.status.front());
        meta["base_good_frames"]=current.value("good_frames","");
        meta["base_age_s"]=std::to_string(clockSeconds()-heartbeat);
        auto& frames=session["frames"];
        require(frames.size()<600,"frame_limit");
        J frame={{"stamp_ns",info.header.stamp.toNSec()},{"meta",meta}};
        validate(frame,frames.empty()?nullptr:&frames.back(),session.value("segment",""));
        frame["sha256"]=storeScan(root,frames.size(),points);
        frames.push_back(frame);
        if(controlled) put(root/"progress.json",canonical(J{{"frames",frames.size()},{"local",meta.at("base_only")=="false"}}));
    }
};
int run(int argc,char** argv){
    pid_t owner=getppid();
    ros::init(argc,argv,"expansion_record");
    require(argc>=3,"invalid_session");
    fs::path base=fs::canonical(argv[1]),root=fs::weakly_canonical(fs::absolute(argv[2]));
    string map,publication;
    double duration=60;
    bool local=false,controlled=false;
    for(int i=3;i<argc;++i){
        string key=argv[i];
        if(key=="--local") local=true;
        else if(key=="--controlled") controlled=true;
        else if(key=="--map-id" && i+1<argc) map=argv[++i];
        else if(key=="--publication-id" && i+1<argc) publication=argv[++i];
        else if(key=="--duration" && i+1<argc) duration=std::stod(argv[++i]);
        else throw std::invalid_argument("invalid_option");
    }
    auto relative=root.lexically_relative(base);
    require(!map.empty() && duration>=2 && duration<=100 && !relative.empty() && *relative.begin()==".." &&
        (!local || (controlled && root.filename().string().size()==32)),"invalid_session");
    Capture c;
    auto& session=c.session;
    session={{"schema",1},{"map_id",map},{"publication",publication},{"map_revision",revision(base)},
             {"frames",J::array()},{"state","recording"},{"peak_queue",0},{"reason",""}};
    if(local) session["segment"]=root.filename().string();
    require(fs::create_directories(root),"session_exists");
    ros::NodeHandle node;
    string topic="/super_lio/validation/";
    auto pub=node.advertise<std_msgs::String>(topic+"status",1);
    ros::Publisher lease;
    if(local) lease=node.advertise<std_msgs::Header>(topic+"lease",1);
    auto report=[&](){
        J checkpoint=session;
        checkpoint["checksum"]=digest(session);
        put(root/"session.json",canonical(checkpoint));
        J status;
        for(auto key:{"map_id","map_revision","state","reason"}) status[key]=session.at(key);
        status["frames"]=session.at("frames").size();
        std_msgs::String out;
        out.data=status.dump();
        pub.publish(out);
    };
    report();
    auto sub=node.subscribe("/super_lio/localization_status",4,&Capture::health,&c);
    message_filters::Subscriber<Info> info(node,topic+"frame",4);
    message_filters::Subscriber<CloudMsg> cloud(node,topic+"cloud",4);
    message_filters::TimeSynchronizer<Info,CloudMsg> sync(info,cloud,4);
    sync.registerCallback(&Capture::pair,&c);
    double begin=clockSeconds(),last=begin,nextLease=0;
    try {
        while(true){
            ros::spinOnce();
            double now=clockSeconds();
            require(ros::ok() && (!controlled || (getppid()==owner && !fs::exists(root/"abort"))),"interrupted");
            if(!c.fault.empty()) throw std::invalid_argument(c.fault);
            if(!c.started){
                require(now-begin<10,"base_timeout");
                if(!c.ready(now)){ros::WallDuration(.02).sleep();continue;}
                begin=last=now;
                c.started=true;
            }
            require(c.ready(now),"base_lost");
            require(now-last<1,"frame_timeout");
            bool seal=controlled && fs::exists(root/"seal");
            if(seal || now-begin>=duration){
                require(!controlled || seal,"missing_stop_confirmation");
                auto& frames=session["frames"];
                require(frames.size()>=7,"too_short");
                for(int i=1;i<=3;++i) require(frames.at(frames.size()-i).at("meta").at("base_only")=="true","missing_return_anchor");
                require(revision(base)==session.at("map_revision"),"parent_changed");
                require(!controlled || (getppid()==owner && !fs::exists(root/"abort")),"interrupted");
                session["state"]="sealed";
                break;
            }
            if(local && now>=nextLease){
                std_msgs::Header h;
                h.frame_id=root.filename().string();
                h.stamp=ros::Time::now();
                lease.publish(h);
                nextLease=now+.09;
            }
            if(c.pending.empty()){ros::WallDuration(.01).sleep();continue;}
            last=c.pending.front().received;
            c.append(root,controlled);
            report();
        }
    }catch(const std::exception& error){
        session["state"]="failed";
        session["reason"]=string(error.what()).substr(0,64);
        report();
        throw;
    }
    report();
    return 0;
}
}
int main(int argc,char** argv){
    try{return expansion::run(argc,argv);}
    catch(const std::exception& error){std::cerr<<error.what()<<std::endl;return 1;}
}

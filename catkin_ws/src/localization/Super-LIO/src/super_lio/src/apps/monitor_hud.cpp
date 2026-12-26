#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Float32.h>
#include <jsk_rviz_plugins/OverlayText.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <numeric>
#include <sstream>
#include <string>

namespace {
using Text=jsk_rviz_plugins::OverlayText;
using Number=std_msgs::Float32;
using std::string;

class Hud {
    ros::NodeHandle node{"~"};
    ros::Subscriber odom,imu,timing;
    ros::Timer timer;
    std::map<string,ros::Publisher> pubs;
    string process;
    int window=10,pid=-1;
    bool active=false,header=false,reset=false,debug=false;
    double base=100,gap=.5,last=0,total=0,priorTime=0;
    long long ticks=-1;
    size_t count=0;
    std::deque<double> history;
    void text(const string& topic,const string& message){
        Text out;
        out.text=message;
        out.width=360; out.height=70; out.left=out.top=10;
        out.text_size=18; out.line_width=2;
        out.bg_color.a=.35;
        out.fg_color.r=out.fg_color.g=out.fg_color.b=out.fg_color.a=1;
        pubs.at(topic).publish(out);
    }
    void number(const string& topic,double value){
        Number out;
        out.data=value;
        pubs.at(topic).publish(out);
    }
    static string fmt(double v,int decimals=2){
        std::ostringstream ss;
        ss<<std::fixed<<std::setprecision(decimals)<<v;
        return ss.str();
    }
    static double norm(const geometry_msgs::Vector3& v){return std::hypot(v.x,v.y,v.z);}
    void onOdom(const nav_msgs::Odometry::ConstPtr& msg){
        text("overlay_linear","Linear Speed |v| = "+fmt(norm(msg->twist.twist.linear))+" m/s");
        text("overlay_current_time","Process Time Current & Mean");
        text("overlay_current_cpu","CPU Usage Current & Mean");
        last=(header && !msg->header.stamp.isZero()?msg->header.stamp:ros::Time::now()).toSec();
        if(!active){
            active=true;
            history.clear();
            total=0;
            count=0;
            ticks=-1;
            cpu();
        }
    }
    void onImu(const sensor_msgs::Imu::ConstPtr& msg){
        text("overlay_angular","Angular Speed |ω| = "+fmt(norm(msg->angular_velocity)*180/3.14159265359)+" deg/s");
    }
    void onTime(const geometry_msgs::PoseStamped::ConstPtr& msg){
        auto& p=msg->pose.position;
        number("plotter_proc_time_current",p.x);
        number("plotter_proc_time_mean",p.y);
        text("badge_current",fmt(p.x)+" ms");
        text("badge_mean",fmt(p.y)+" ms");
    }
    int findProcess(){
        if(process.empty()) return getpid();
        std::error_code ec;
        for(auto& entry:std::filesystem::directory_iterator("/proc",ec)){
            string id=entry.path().filename().string(),name;
            if(id.find_first_not_of("0123456789")!=string::npos) continue;
            std::ifstream comm(entry.path()/"comm");
            std::getline(comm,name);
            if(name.find(process)!=string::npos) return std::stoi(id);
        }
        return -1;
    }
    double cpu(){
        if(pid<0) pid=findProcess();
        string line;
        std::ifstream stat("/proc/"+std::to_string(pid)+"/stat");
        std::getline(stat,line);
        auto end=line.rfind(')');
        if(end==string::npos){pid=-1;ticks=-1;return 0;}
        std::istringstream fields(line.substr(end+1));
        string skip;
        for(int field=3;field<14;++field) fields>>skip;
        long long user,system;
        if(!(fields>>user>>system)) return 0;
        double now=ros::SteadyTime::now().toSec();
        double percent=ticks<0 || now<=priorTime?0:
            100.*(user+system-ticks)/sysconf(_SC_CLK_TCK)/(now-priorTime);
        ticks=user+system;
        priorTime=now;
        return std::max(0.,percent);
    }
    void onTimer(const ros::TimerEvent&){
        if(!active) return;
        double elapsed=ros::Time::now().toSec()-last;
        if(debug) ROS_DEBUG_STREAM("odometry gap "<<elapsed);
        if(elapsed>gap){
            active=false;
            if(reset) number("linear_gauge_cpu",0.);
            return;
        }
        double raw=cpu();
        history.push_back(raw);
        if(history.size()>size_t(window)) history.pop_front();
        double ratio=std::clamp(std::accumulate(history.begin(),history.end(),0.)/history.size()/base,0.,1.);
        total+=raw;
        double avg=std::clamp(total/(++count)/base*100.,0.,100.);
        number("linear_gauge_cpu",ratio);
        number("cpu_avg_percent",avg);
        text("badge_cpu",fmt(ratio*100,1)+"%");
        text("badge_cpu_mean",fmt(avg,1)+"%");
    }
public:
    Hud(){
        process=node.param<string>("process_name","");
        window=std::max(1,node.param("cpu_window",10));
        base=std::max(1e-6,node.param("cpu_base_percent",100.*sysconf(_SC_NPROCESSORS_ONLN)));
        gap=node.param("odom_gap_timeout",.5);
        header=node.param("use_header_stamp",false);
        debug=node.param("debug",false);
        reset=node.param("reset_gauge_when_idle",true);
        for(auto key:{"overlay_linear","overlay_angular","overlay_current_time","overlay_current_cpu",
                      "badge_current","badge_mean","badge_cpu","badge_cpu_mean"})
            pubs[key]=node.advertise<Text>(key,1,true);
        for(auto key:{"plotter_proc_time_current","plotter_proc_time_mean","linear_gauge_cpu","cpu_avg_percent"})
            pubs[key]=node.advertise<Number>(key,10);
        ros::NodeHandle topics;
        odom=topics.subscribe(node.param<string>("odom_topic","/odom"),50,&Hud::onOdom,this);
        imu=topics.subscribe(node.param<string>("imu_topic","/imu/data"),50,&Hud::onImu,this);
        timing=topics.subscribe(node.param<string>("proc_time_topic","/lio/processing_time"),50,&Hud::onTime,this);
        timer=node.createTimer(ros::Duration(std::max(.01,node.param("cpu_interval",.5))),&Hud::onTimer,this);
    }
};
}
int main(int argc,char** argv){
    ros::init(argc,argv,"sys_monitor_hud");
    Hud hud;
    ros::spin();
}

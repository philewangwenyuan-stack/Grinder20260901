#include "segment.hpp"
#include <chrono>
#include <iostream>
#include <sys/resource.h>
#include <yaml-cpp/yaml.h>

namespace expansion {
namespace {
J controls(const Segment& segment,const J& targets){
    require(targets.is_array() && targets.size()<=100,"bad_controls");
    J rows=J::array(),maxima=J::array(),p95=J::array();
    std::vector<double> errors[2];
    for(const auto& target:targets){
        int i=target.at("frame").get<int>();
        auto point=[](const J& p){
            require(p.is_array() && p.size()==3,"control_point");
            Point v(p.at(0).get<double>(),p.at(1).get<double>(),p.at(2).get<double>());
            require(v.allFinite(),"control_point");
            return v;
        };
        Point imu=point(target.at("imu_xyz")),truth=point(target.at("map_xyz"));
        Pose before=transform(segment.frames().at(i).at("meta").at("map_from_imu"));
        errors[0].push_back((before*imu.homogeneous()-truth).norm());
        errors[1].push_back((segment.poses.at(i)*imu.homogeneous()-truth).norm());
        rows.push_back(J::array({errors[0].back(),errors[1].back()}));
    }
    if(rows.empty()) return J{{"count",0}};
    for(auto& values:errors){
        std::sort(values.begin(),values.end());
        double k=.95*(values.size()-1);
        auto lo=size_t(k);
        maxima.push_back(values.back());
        p95.push_back(values[lo]+(k-lo)*(values[size_t(std::ceil(k))]-values[lo]));
    }
    return J{{"count",rows.size()},{"before_after_m",rows},{"max_m",maxima},{"p95_m",p95}};
}
void inspect(const fs::path& base,const fs::path& root,const fs::path& out,const J& targets){
    for(const auto& parent:{base,root}){
        auto relative=out.lexically_relative(parent);
        require(!relative.empty() && *relative.begin()=="..","nested_output");
    }
    require(fs::create_directories(out),"output_exists");
    auto start=std::chrono::steady_clock::now();
    J report={{"state","incomplete"},{"publishable",false},{"compute_backend","cpp"}};
    put(out/"report.json",canonical(report));
    try {
        auto input=J::parse(bytes(root/"session.json"));
        J spec={{"map",input.at("map_id")},{"parent",input.at("publication")},{"revision",revision(base)}};
        std::vector<Segment> segments{{root,sealed(root,spec),{}}};
        auto& segment=segments.front();
        std::vector<Scan> loc,plan;
        segment.replay(Index(pcd(base/"loc_map.pcd")),Index(pcd(base/"plan_map.pcd")),loc,plan);
        report.update(segment.report);
        report["controls"]=controls(segment,targets);
        report["map_id"]=spec.at("map");
        report["map_revision"]=spec.at("revision");
        report["session"]=segment.id();
        report["loc_added"]=loc.front().rows();
        report["plan_added"]=plan.front().rows();
        report["peak_queue"]=input.value("peak_queue",0);
        pcd(base/"loc_map.pcd",out/"preview_loc.pcd",loc.front());
        pcd(base/"plan_map.pcd",out/"preview_plan.pcd",plan.front());
        fs::create_directory(out/"bundle");
        report["grid"]=render(out,base,plan.front(),segments,false).at("grid");
        fs::rename(out/"bundle/map.pgm",out/"preview.pgm");
        auto meta=YAML::LoadFile((out/"bundle/map.yaml").string());
        meta["image"]="preview.pgm";
        put(out/"preview.yaml",YAML::Dump(meta));
        fs::remove(out/"bundle/map.yaml");
        fs::remove(out/"bundle");
        require(revision(base)==spec.at("revision"),"parent_changed");
        report["state"]="review_only";
    }catch(const std::exception& error){
        report["state"]="failed";
        report["reason"]=error.what();
        put(out/"report.json",canonical(report));
        throw;
    }
    struct rusage stats{};
    getrusage(RUSAGE_SELF,&stats);
    report["peak_rss_kib"]=stats.ru_maxrss;
    report["elapsed_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    put(out/"report.json",canonical(report));
}
}
}
int main(int argc,char** argv){
    using namespace expansion;
    if(argc!=4 && !(argc==6 && string(argv[4])=="--controls")) return 2;
    try{
        inspect(fs::canonical(argv[1]),fs::canonical(argv[2]),fs::weakly_canonical(fs::absolute(argv[3])),
                argc==6?J::parse(bytes(argv[5])):J::array());
        return 0;
    }catch(const std::exception& error){
        std::cerr<<error.what()<<std::endl;
        return 1;
    }
}

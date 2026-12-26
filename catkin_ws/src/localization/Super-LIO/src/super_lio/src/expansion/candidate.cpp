#include "segment.hpp"
#include <opencv2/core.hpp>
#include <sys/resource.h>
#include <chrono>
#include <iostream>
#include <sys/prctl.h>
#include <unistd.h>
#include <csignal>
namespace expansion {
static double seconds(){
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
string build(const fs::path& job){
    double begin=seconds();
    auto raw=bytes(job/"geometry-request.json");
    J spec=J::parse(raw);
    const auto& dirs=spec.at("segments");
    require(spec.at("schema")==1 && spec.at("job")==job.filename().string() &&
        dirs.is_array() && !dirs.empty() && dirs.size()<=8,"invalid_request");
    fs::path base=fs::canonical(spec.at("assets").get<string>()),bundle=job/"bundle";
    require(revision(base)==spec.at("revision"),"parent_changed");
    uint64_t source=0,input=0;
    for(auto& f:fs::directory_iterator(base)) if(f.is_regular_file()) source+=f.file_size();
    std::vector<Segment> segments;
    J ids=J::array();
    for(auto& item:dirs){
        fs::path root=fs::canonical(item.get<string>());
        for(auto& f:fs::recursive_directory_iterator(root)) if(f.is_regular_file()) input+=f.file_size();
        segments.push_back({root,sealed(root,spec),{}});
        require(segments.back().calibration()==segments.front().calibration(),"calibration_changed");
        ids.push_back(segments.back().id());
    }
    require(fs::space(job).available>(dirs.size()+3)*source+4*input+(1ULL<<30),"insufficient_storage");
    std::vector<Scan> loc,plan;
    double indexed;
    {
        Index original(pcd(base/"loc_map.pcd")),obstacles(pcd(base/"plan_map.pcd"));
        indexed=seconds();
        for(auto& seg:segments) seg.replay(original,obstacles,loc,plan);
    }
    double replayed=seconds();
    require(fs::create_directory(bundle),"bundle_exists");
    Scan newLoc=merge(loc),newPlan=merge(plan);
    pcd(base/"loc_map.pcd",bundle/"loc_map.pcd",newLoc);
    pcd(base/"plan_map.pcd",bundle/"plan_map.pcd",newPlan);
    J result=render(job,base,newPlan,segments,spec.value("free_space",false));
    result["map"]=spec.at("map");
    result["parent"]=spec.at("parent");
    result["base"]=spec.at("revision");
    result["segments"]=ids;
    result["points"]=newLoc.rows();
    result["asset"]=revision(bundle);
    double rendered=seconds();
    qualify(job,spec,result,segments,loc);
    require(revision(base)==spec.at("revision") && revision(bundle)==result.at("asset"),"assets_changed");
    struct rusage stats{};
    getrusage(RUSAGE_SELF,&stats);
    J metrics={{"load_s",indexed-begin},{"replay_s",replayed-indexed},{"merge_grid_s",rendered-replayed},
        {"verify_s",seconds()-rendered},{"parent_bytes",source},{"input_bytes",input},{"peak_rss_kib",stats.ru_maxrss}};
    string receipt=canonical(J{{"schema",1},{"request",sha(raw)},{"metrics",metrics},{"result",result}});
    put(job/"geometry.json",receipt);
    return sha(receipt);
}
}  // namespace expansion
int main(int argc,char** argv){
    if(argc!=2) return 2;
    // Do not outlive cancellation or death of the scheduler's binding worker.
    pid_t owner=getppid();
    if(owner==1 || prctl(PR_SET_PDEATHSIG,SIGTERM)!=0 || owner!=getppid()) return 2;
    try{
        cv::setNumThreads(1);
        std::cout<<expansion::build(std::filesystem::canonical(argv[1]))<<std::endl;
        return 0;
    }catch(const std::exception& error){
        std::cerr<<error.what()<<std::endl;
        return 1;
    }
}

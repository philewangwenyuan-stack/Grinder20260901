#include "trial.hpp"
#include "io.hpp"
#include "matching.hpp"

namespace expansion {
TrialReference::~TrialReference()=default;
TrialReference::TrialReference(const string& directory){
    fs::path bundle=directory;
    auto path=bundle/"trial-reference.json";
    if(!fs::exists(path)) return;
    J ref=J::parse(bytes(path,16384));
    marker_=ref.at("marker").get<string>();
    operation=ref.at("operation").get<string>();
    base=ref.at("base").get<string>();
    if(!active()) return;
    fs::path old=ref.at("path").get<string>();
    require(!operation.empty() && base.size()==64 && base!=ref.at("asset") &&
        old.filename()==base && revision(old)==base && revision(bundle)==ref.at("asset"),"trial_identity");
    parent_=std::make_unique<Index>(pcd(old/"loc_map.pcd"));
    candidate_=std::make_unique<Index>(pcd(bundle/"loc_map.pcd"));
}
bool TrialReference::active(){
    if(marker_.empty()) return false;
    if(checks_++%10) return true;
    auto state=J::parse(bytes(marker_,65536));
    if(state.value("accepted",false) || state.value("operation","")!=operation ||
            !state.value("trial",false) || state.value("base","")!=base){
        parent_.reset();
        candidate_.reset();
        marker_.clear();
        return false;
    }
    return true;
}
bool TrialReference::verify(const Scan& points,const Pose& pose) const {
    if(!parent_ || !candidate_) return false;
    try {
        Cloud data=world(points,pose);
        XY center=pose.col(3).head<2>();
        Stats a,b;
        Point original=parent_->match(data,center,a).first;
        Point delta=candidate_->match(data,center,b).first-original;
        return original.head<2>().norm()<=.04 && std::abs(original.z())<=.015 &&
            delta.head<2>().norm()<=.02 && std::abs(delta.z())<=.01 &&
            a.rms<=.06 && b.rms<=std::min(.06,a.rms+.01);
    }catch(const std::invalid_argument&){ return false; }
}
}  // namespace expansion

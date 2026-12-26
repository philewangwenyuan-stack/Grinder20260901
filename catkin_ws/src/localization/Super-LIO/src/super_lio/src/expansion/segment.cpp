#include "segment.hpp"
#include "support.hpp"
#include <chrono>
namespace expansion {
void Segment::replay(const Index& base,const Index& plan,std::vector<Scan>& loc,std::vector<Scan>& obstacles){
    int n=frames().size();
    Cloud absolute=Cloud::Zero(n,3),edges=Cloud::Zero(n-1,3);
    Mask fixed(n);
    std::vector<Stats> stats(n);
    std::unique_ptr<Index> local;
    XY center;
    int64_t lastAnchor=0;
    for(int i=0;i<n;++i){
        const auto& f=frames().at(i);
        Pose pose=transform(f.at("meta").at("map_from_imu"));
        if(!i) center=pose.col(3).head<2>();
        poses.push_back(pose);
        Cloud points=world(scan(root,i,f),pose);
        auto stamp=f.at("stamp_ns").get<int64_t>();
        fixed[i]=f.at("meta").at("base_only")=="true";
        Mask known;
        if(fixed[i]){
            Point step;
            std::tie(step,known)=base.match(points,center,stats[i]);
            lastAnchor=stamp;
            absolute.row(i)=step.transpose();
            if(i<3 || i+3>=n || !fixed[i-1]) base.check_alias(apply(select(points,known),center,step));
        }else{
            require(stamp-lastAnchor<=12000000000LL,"local_tracking_limit");
            known=base.known(points,.2,false);
        }
        Cloud novel=select(points,known,false);
        if(local && novel.rows()>=30){
            Stats relative;
            auto edge=local->match(novel,center,relative);
            edges.row(i-1)=edge.first.transpose();
            if(fixed[i] && fixed[i-1]){
                Point diff=(edges.row(i-1)-absolute.row(i)+absolute.row(i-1)).transpose();
                require(diff.head<2>().norm()<.06 && std::abs(diff.z())<.02,"layer_conflict");
            }
            if(session.value("segment","").empty()) novel=select(novel,edge.second);
        }else if(i) require(fixed[i] && fixed[i-1],"broken_relative_edge");
        local.reset();
        if(novel.rows()>=30) local=std::make_unique<Index>(std::move(novel));
    }
    auto begin=std::chrono::steady_clock::now();
    Cloud steps=solve(std::move(absolute),fixed,edges);
    report["solve_ms"]=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    report["local_frames"]=std::count(fixed.begin(),fixed.end(),false);
    double length=0;
    Support support;
    double excursion=0;
    for(int i=0;i<n;++i){
        Point step=steps.row(i).transpose();
        require(step.head<2>().norm()<.12 && std::abs(step.z())<.04,"trajectory_drift");
        Cloud points=apply(world(scan(root,i,frames().at(i)),poses[i]),center,step);
        if(fixed[i]){
            Stats after;
            Point err=base.match(points,center,after).first;
            require(err.head<2>().norm()<.04 && std::abs(err.z())<.015 && after.rms<=stats[i].rms+.005,"seam");
        }
        if(i && (!fixed[i] || !fixed[i-1])){
            Point err=(steps.row(i)-steps.row(i-1)-edges.row(i-1)).transpose();
            require(err.head<2>().norm()<=.035 && std::abs(err.z())<=.01,"return_drift");
        }
        poses[i]=update_pose(poses[i],center,step);
        XY xy=poses[i].col(3).head<2>();
        if(i) length+=(xy-poses[i-1].col(3).head<2>()).norm();
        J pose=J::array();
        for(int row=0;row<3;++row){
            const auto& p=poses[i];
            pose.push_back(J::array({p(row,0),p(row,1),p(row,2),p(row,3)}));
        }
        report["frames"].push_back(J{{"stamp_ns",frames().at(i).at("stamp_ns")},{"map_from_imu",pose},
            {"correction",J::array({step.x(),step.y(),step.z()})},
            {"base",{{"rms",stats[i].rms},{"overlap",stats[i].overlap}}}});
        double distance=(xy-poses.front().col(3).head<2>()).norm();
        if(i<3 || i+3>=n) require(distance<.5,"missing_revisit");
        excursion=std::max(excursion,distance);
        support.add(select(points,base.known(points,.2,false),false),xy);
    }
    report["path_length_m"]=length;
    report["excursion"]=excursion;
    report["return_distance"]=(poses.back().col(3).head<2>()-poses.front().col(3).head<2>()).norm();
    report["duration"]=(frames().back().at("stamp_ns").get<int64_t>()-frames().front().at("stamp_ns").get<int64_t>())*1e-9;
    require(excursion>=.6,"missing_revisit");
    Cloud delta=support.stable();
    delta=select(delta,base.known(delta,.2,true),false);
    require(delta.rows()>=30,"insufficient_stable_points");
    loc.emplace_back(delta.cast<float>());
    Mask mask=plan.known(delta,.2,true);
    for(int i=0;i<delta.rows();++i) mask[i]=!mask[i] && delta(i,2)>=-.08 && delta(i,2)<=.6;
    obstacles.emplace_back(select(delta,mask).cast<float>());
}
}  // namespace expansion

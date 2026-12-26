#include "segment.hpp"
#include <Eigen/Eigenvalues>
namespace expansion {
namespace {
double percentile(std::vector<double> values){
    require(!values.empty(),"missing_samples");
    std::sort(values.begin(),values.end());
    double index=(values.size()-1)*.95;
    auto lo=size_t(index);
    return values[lo]+(index-lo)*(values[size_t(std::ceil(index))]-values[lo]);
}
double spread(const Cloud& xyz){
    require(xyz.rows()>=3 && xyz.allFinite(),"invalid_samples");
    Eigen::MatrixXd centered=xyz.leftCols<2>().rowwise()-xyz.leftCols<2>().colwise().mean();
    Eigen::Matrix2d cov=centered.transpose()*centered/(xyz.rows()-1);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov,Eigen::EigenvaluesOnly);
    require(eig.info()==Eigen::Success,"invalid_covariance");
    return eig.eigenvalues().minCoeff();
}
double side(const Scan& points,const Index& other){
    std::vector<double> near;
    for(int i=0;i<points.rows();++i){
        double d=other.distance(points.row(i).transpose().cast<double>(),.35);
        if(d<=.35) near.push_back(d);
    }
    require(near.size()>=std::max(30.,.3*points.rows()),"seam_overlap");
    double err=percentile(std::move(near));
    require(err<=.08,"seam_error");
    return err;
}
J seams(const std::vector<Scan>& parts){
    J result=J::array();
    std::vector<std::unique_ptr<Index>> indexes(parts.size());
    auto index=[&](size_t i)->const Index&{
        if(!indexes[i]) indexes[i]=std::make_unique<Index>(parts[i].cast<double>());
        return *indexes[i];
    };
    for(size_t i=0;i<parts.size();++i) for(size_t j=0;j<i;++j){
        J boxes=J::array();
        for(size_t k:{i,j}){
            auto lo=parts[k].colwise().minCoeff().eval(),hi=parts[k].colwise().maxCoeff().eval();
            boxes.push_back(J::array({J::array({lo[0],lo[1]}),J::array({hi[0],hi[1]})}));
        }
        bool separate=false;
        for(int d=0;d<2;++d) for(int a=0;a<2;++a)
            separate|=boxes[a][0][d].get<double>()-boxes[1-a][1][d].get<double>()>.35;
        // Segment::replay already required three parent anchors at both ends.
        if(separate) result.push_back(J{{"bounds",boxes}});
        else result.push_back(J::array({side(parts[i],index(j)),side(parts[j],index(i))}));
    }
    return result;
}
Point xyz(const J& p){
    require(p.is_array() && p.size()==3,"control_point");
    Point v(p.at(0).get<double>(),p.at(1).get<double>(),p.at(2).get<double>());
    require(v.allFinite(),"control_point");
    return v;
}
double survey(const Segment& src,const J& proof){
    const auto& controls=proof.at("controls");
    require(controls.is_array() && controls.size()>=3 && controls.size()<=100,"control_count");
    std::set<int> used;
    std::vector<double> before,after;
    Cloud positions(controls.size(),3);
    for(const auto& item:controls){
        int i=item.at("frame").get<int>();
        require(item.at("frame").is_number_integer() && i>=0 && size_t(i)<src.poses.size(),"control_frame");
        used.insert(i);
        Point truth=xyz(item.at("map_xyz")),imu=xyz(item.at("imu_xyz"));
        positions.row(before.size())=truth.transpose();
        Pose old=transform(src.frames().at(i).at("meta").at("map_from_imu"));
        before.push_back((old*imu.homogeneous()-truth).norm());
        after.push_back((src.poses.at(i)*imu.homogeneous()-truth).norm());
    }
    double worst=*std::max_element(after.begin(),after.end());
    require(used.size()>=3 && spread(positions)>=.01 && worst<=.05 && percentile(after)<=percentile(before)+.01,"control_error");
    return worst;
}
J recheck(const Segment& test,const Index& original,const Index& candidate,const Scan& points,bool automatic){
    std::vector<int> votes(points.rows(),0);
    std::set<string> voted;
    XY lo,hi;
    double rms=0,worst=0;
    int covered=0;
    for(size_t i=0;i<test.frames().size();++i){
        const auto& f=test.frames().at(i);
        require(f.at("meta").at("base_only")=="true","recheck_needs_base");
        Pose pose=transform(f.at("meta").at("map_from_imu"));
        XY pivot=pose.col(3).head<2>();
        if(!i) lo=hi=pivot;
        lo=lo.cwiseMin(pivot);
        hi=hi.cwiseMax(pivot);
        Cloud raw=world(scan(test.root,i,f),pose);
        Stats oldStat,newStat;
        Point old=original.match(raw,pivot,oldStat).first;
        Point diff=candidate.match(raw,pivot,newStat).first-old;
        if(!i || i+1==test.frames().size()) candidate.check_alias(raw);
        require(diff.head<2>().norm()<=.02 && std::abs(diff.z())<=.01 &&
            newStat.rms<=std::min(.06,oldStat.rms+.01),"recheck_drift");
        rms=std::max(rms,newStat.rms);
        // A stationary revisit may legitimately repeat an identical cloud. It
        // must pass localization again but may never supply a second vote.
        if(!automatic || !voted.insert(f.at("sha256").get<string>()).second) continue;
        // Only the parent fit may align independent observations for voting.
        Index observed(apply(std::move(raw),pivot,old));
        std::vector<double> distances;
        for(int k=0;k<points.rows();++k){
            double d=observed.distance(points.row(k).transpose().cast<double>(),.1);
            if(d<=.05) ++votes[k];
            if(d<=.10) distances.push_back(d);
        }
        if(distances.size()>=30){
            ++covered;
            worst=std::max(worst,percentile(std::move(distances)));
        }
    }
    require((hi-lo).norm()>=.5,"recheck_trajectory");
    J result={{"session",test.id()},{"worst_rms",rms}};
    if(automatic){
        double ratio=double(std::count_if(votes.begin(),votes.end(),[](int n){return n>=3;}))/votes.size();
        require(covered>=5 && ratio>=.90 && worst<=.05 && spread(points.cast<double>())>=.04,"recheck_coverage");
        result["support"]=ratio;
        result["max_error"]=worst;
    }
    return result;
}
}
void qualify(const fs::path& job,const J& spec,J& result,const std::vector<Segment>& segments,const std::vector<Scan>& parts){
    try{
        const auto& grid=result.at("grid");
        require(grid.at("conflicts")==0,"grid_conflict");
        require(grid.at("occupied_added")!=0 || grid.at("free_added")!=0,"empty_grid_delta");
        bool automatic=spec.value("automatic",false);
        std::set<string> used;
        J anchors=J::array(),checks=J::array();
        auto remember=[&](const Segment& seg){
            require(used.insert(seg.id().get<string>()).second,"duplicate_session");
            std::set<string> current;
            for(const auto& f:seg.frames()){
                string hash=f.at("sha256").get<string>();
                require(!used.count(hash),"duplicate_scan");
                current.insert(hash);
            }
            used.insert(current.begin(),current.end());
        };
        for(const auto& seg:segments){
            remember(seg);
            anchors.push_back(true);
            if(fs::exists(seg.root/"survey.json")) automatic=false;
        }
        J pairs=seams(parts);
        auto calibration=digest(segments.front().calibration());
        Index original(pcd(fs::path(spec.at("assets").get<string>())/"loc_map.pcd"));
        Index candidate(pcd(job/"bundle/loc_map.pcd"));
        auto tests=spec.value("tests",J::object());
        string policy=automatic?"independent-r6.1":"fixed-base-r3.1";
        for(size_t i=0;i<segments.size();++i){
            auto& source=segments.at(i);
            string name=source.root.filename().string();
            result["failed_part"]=name;
            auto path=source.root/"recheck";
            if(tests.contains(name)){
                string id=tests.at(name).get<string>();
                require(!id.empty() && id!="." && id!=".." && fs::path(id).filename()==id,"invalid_recheck");
                path=source.root.parent_path()/id;
            }
            require(fs::is_regular_file(path/"session.json"),"missing_recheck");
            Segment test{path,sealed(path,spec),{}};
            remember(test);
            require(test.calibration()==source.calibration(),"calibration_changed");
            J proof={{"recheck",test.id()},{"policy",policy},{"source",source.id()}};
            if(automatic){
                require(test.frames().front().at("stamp_ns")>source.frames().back().at("stamp_ns"),"recheck_time");
            }else{
                proof=J::parse(bytes(source.root/"survey.json"));
                require(proof.at("policy")==policy && proof.at("session")==source.id() &&
                    proof.at("site_approved")==true && proof.at("calibration")==calibration &&
                    proof.at("recheck")==test.id(),"survey_identity");
            }
            J check=recheck(test,original,candidate,parts.at(i),automatic);
            if(!automatic) check["max_error"]=survey(source,proof);
            check["source"]=source.id();
            check["survey"]=digest(proof);
            checks.push_back(check);
        }
        result.erase("failed_part");
        result["controls_verified"]=!automatic;
        result["automatic"]=automatic;
        result["localization_verified"]=true;
        result["cross_segment_verified"]=true;
        result["evidence"]={{"policy",policy},{"calibration",calibration},{"checks",checks},{"seams",pairs},{"baseAnchors",anchors}};
        result["geometry_verified"]=true;
    }catch(const std::invalid_argument& error){
        result["geometry_verified"]=false;
        result["review_reason"]=error.what();
    }catch(const std::exception&){
        result["geometry_verified"]=false;
        result["review_reason"]="invalid_recheck";
    }
}
}  // namespace expansion

#pragma once
#include "io.hpp"
#include "matching.hpp"
namespace expansion {
struct Segment {
    fs::path root;
    J session;
    std::vector<Pose> poses;
    J report=J::object();
    const J& frames() const {return session.at("frames");}
    const J& id() const {return session.at("checksum");}
    J calibration() const {
        const auto& m=frames().at(0).at("meta");
        return J::array({m.at("imu_from_lidar"),m.at("imu_from_base")});
    }
    void replay(const Index& base,const Index& plan,std::vector<Scan>& loc,std::vector<Scan>& obstacles);
};
J render(const fs::path&,const fs::path&,const Scan&,const std::vector<Segment>&,bool);
void qualify(const fs::path&,const J&,J&,const std::vector<Segment>&,const std::vector<Scan>&);
}  // namespace expansion

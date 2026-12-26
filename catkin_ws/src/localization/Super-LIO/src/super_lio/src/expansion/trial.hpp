#pragma once
#include "common.hpp"

namespace expansion {
class Index;
// Read-only comparison. The two fits share the current IMU pose and scan,
// never the correspondence index or any estimator updates.
class TrialReference {
    std::unique_ptr<Index> parent_, candidate_;
    std::string marker_;
    int checks_=0;
public:
    std::string base,operation;
    explicit TrialReference(const std::string& directory);
    ~TrialReference();
    bool active();
    bool verify(const Scan& scan,const Pose& pose) const;
};
}

#pragma once
#include "common.hpp"
#include "OctVoxMap/tsl/robin_hood.h"
#include <map>
namespace expansion {
using Key = std::array<int64_t,3>;
struct VoxelHash {
    size_t operator()(const Key& k) const noexcept {
        return robin_hood::hash_bytes(k.data(),sizeof(int64_t)*3);
    }
};

// Use the same half-open 8 cm voxels and first-observation order as the
// original replay, including negative coordinates. Hash collisions compare XYZ.
template<class Row>
Key voxel(const Row& point) {
    using Scalar=typename Row::Scalar;
    Key key{};
    for (int k=0; k<3; ++k) {
        double cell=std::floor(point[k]/Scalar(.08));
        require(std::isfinite(cell) && std::abs(cell)<9e18,"invalid_voxel");
        key[k]=static_cast<int64_t>(cell);
    }
    return key;
}

class Support {
    struct Cell {
        XY first;
        Point sum=Point::Zero();
        int count=0;
        double span=0;
    };
    robin_hood::unordered_flat_map<Key,size_t,VoxelHash> slots_;
    std::vector<Cell> cells_;
public:
    void add(const Cloud& novel, const XY& xy) {
        require(xy.allFinite() && novel.rows()<=8192,"invalid_cloud");
        std::map<Key,int> frame;
        for (int i=0; i<novel.rows(); ++i) frame.emplace(voxel(novel.row(i)),i);
        for (auto& item:frame) {
            auto found=slots_.emplace(item.first,cells_.size());
            if (found.second) {
                require(cells_.size()<200000,"voxel_budget");
                cells_.push_back(Cell{xy});
            }
            Cell& cell=cells_[found.first->second];
            ++cell.count;
            cell.span=std::max(cell.span,(xy-cell.first).norm());
            cell.sum+=novel.row(item.second).transpose();
        }
    }
    Cloud stable() const {
        Cloud result(cells_.size(),3);
        int n=0;
        for (const Cell& cell:cells_) if (cell.count>=3 && cell.span>=.2)
            result.row(n++)=(cell.sum/cell.count).transpose();
        return result.topRows(n);
    }
};

}  // namespace expansion

#pragma once

#include "SinglePointSeedGrid.h"
#include <Eigen/Geometry>
#include <cstddef>
#include <vector>

namespace rws_native_planning::detail
{
    // One immutable geometric proposal in the cross-point coverage batch.
    // Keeping the source point index beside the seed lets the GPU IK result
    // and the later OpenMP collision result be regrouped without any Python
    // round trip.
    struct CoverageSeedRecord
    {
        std::size_t pointIndex = 0;
        SinglePointSeed seed;
        Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
    };

    struct CoverageSeedBatch
    {
        std::vector<CoverageSeedRecord> records;
        std::vector<std::size_t> offsets;

        void clear(std::size_t pointCount)
        {
            records.clear();
            offsets.assign(pointCount + 1, 0);
        }

        void append(std::size_t pointIndex, const SinglePointSeed& seed,
                    const Eigen::Isometry3d& tcp)
        {
            if(pointIndex >= offsets.size() - 1)return;
            records.push_back({pointIndex, seed, tcp});
            ++offsets[pointIndex + 1];
        }

        void finalize()
        {
            for(std::size_t i=1;i<offsets.size();++i)offsets[i]+=offsets[i-1];
        }

        std::pair<std::size_t,std::size_t> range(std::size_t pointIndex) const
        {
            if(pointIndex + 1 >= offsets.size())return {0,0};
            return {offsets[pointIndex], offsets[pointIndex + 1]};
        }
    };
}

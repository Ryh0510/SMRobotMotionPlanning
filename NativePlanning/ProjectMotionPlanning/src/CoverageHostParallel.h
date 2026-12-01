#pragma once
#include "CollisionWorkerBudget.h"
#include "IndexedSinglePointSeedGrid.h"
#include "SinglePointCoverageBatch.h"
#include <atomic>
#include <exception>
#include <functional>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace rws_native_planning::detail {
// Independent slots only. Exceptions and cancellation fail the complete batch;
// no worker may access a shared mutable robot, cache, or output append cursor.
template<class Work>
int coverageHostParallelFor(std::size_t count, int requestedWorkers, const Work& work) {
    if(!count)return 0;
    if(count>static_cast<std::size_t>(std::numeric_limits<std::ptrdiff_t>::max()))
        throw std::overflow_error("Host coverage range exceeds OpenMP index capacity");
    const int workers=count<8?1:static_cast<int>(std::min<std::size_t>(count,collisionWorkerCount(requestedWorkers)));
    int actualWorkers=1;
    std::atomic<bool> failed{false};
    std::exception_ptr error;
    std::mutex errorMutex;
    #pragma omp parallel num_threads(workers) if(workers>1)
    {
        const auto worker = static_cast<std::size_t>(omp_get_thread_num());
        const auto teamSize = static_cast<std::size_t>(omp_get_num_threads());
        if(worker==0) actualWorkers=static_cast<int>(teamSize);
        const auto perWorker = count / teamSize;
        const auto extra = count % teamSize;
        const auto begin = perWorker * worker + std::min(worker, extra);
        const auto end = begin + perWorker + (worker < extra ? 1 : 0);
        try {
            for(auto i=begin;i<end && !failed.load(std::memory_order_relaxed);++i) work(worker,i);
        }
        catch(...){
            std::lock_guard<std::mutex> lock(errorMutex);
            if(!error)error=std::current_exception();
            failed.store(true,std::memory_order_relaxed);
        }
    }
    if(error)std::rethrow_exception(error);
    return actualWorkers;
}

struct CoverageHostGrid {
    std::size_t point;
    IndexedSinglePointSeedGrid seeds;
    Eigen::Quaterniond rotation;
};

// Materialize the entire native memory/GPU-capacity batch before CUDA starts.
// Global indices preserve the former serial grid order, including cross-grid
// boundaries and tail batches. Offsets remain counts until the caller finalizes.
inline int materializeCoverageHostBatch(const std::vector<CoverageHostGrid>& grids,
    const std::vector<Eigen::Vector3d>& targets,const Eigen::Vector3d& sprayAxis,
    std::size_t begin,std::size_t count,CoverageSeedBatch& batch,int workers,
    const std::function<bool()>& cancelled={}) {
    std::vector<std::size_t> ends;ends.reserve(grids.size());
    std::size_t total=0;
    for(const auto& grid:grids){
        if(grid.point>=targets.size() || grid.point+1>=batch.offsets.size())
            throw std::out_of_range("Coverage grid point is outside the source trajectory");
        if(grid.seeds.size()>std::numeric_limits<std::size_t>::max()-total)
            throw std::overflow_error("Coverage grid index overflow");
        total+=grid.seeds.size();ends.push_back(total);
    }
    if(begin>total || count>total-begin)throw std::out_of_range("Coverage batch is outside the complete grid");
    batch.records.resize(count);
    const int actual=coverageHostParallelFor(count,workers,[&](std::size_t,std::size_t n){
        if(cancelled && cancelled())throw std::runtime_error("Coverage cancelled");
        const auto index=begin+n;
        const auto gi=static_cast<std::size_t>(std::upper_bound(ends.begin(),ends.end(),index)-ends.begin());
        const auto& grid=grids.at(gi);
        const auto seed=grid.seeds.at(index-(gi?ends[gi-1]:0));
        const Eigen::Vector3d desiredAxis=-seed.direction;
        const Eigen::Vector3d sourceAxis=grid.rotation*sprayAxis;
        const Eigen::Quaterniond align=Eigen::Quaterniond::FromTwoVectors(sourceAxis,desiredAxis);
        const Eigen::Quaterniond base=(align*grid.rotation).normalized();
        const Eigen::Quaterniond roll(Eigen::AngleAxisd(seed.roll,desiredAxis));
        const Eigen::Quaterniond rotation=(roll*base).normalized();
        Eigen::Isometry3d tcp=Eigen::Isometry3d::Identity();
        tcp.linear()=rotation.toRotationMatrix();
        tcp.translation()=targets[grid.point]-seed.distance*tcp.linear()*sprayAxis;
        batch.records[n]={grid.point,seed,tcp};
    });
    for(std::size_t g=0;g<grids.size();++g){
        const auto lo=std::max(begin,g?ends[g-1]:0);
        const auto hi=std::min(begin+count,ends[g]);
        if(hi>lo)batch.offsets[grids[g].point+1]+=hi-lo;
    }
    return actual;
}
}

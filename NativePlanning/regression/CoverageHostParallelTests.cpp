#include "CoverageHostParallel.h"
#include <atomic>
#include <iostream>
#include <stdexcept>
using namespace rws_native_planning::detail;
namespace {
void require(bool value,const char* why){if(!value)throw std::runtime_error(why);}
template<class F> void throws(const F& fn,const char* why){bool failed=false;try{fn();}catch(const std::exception&){failed=true;}require(failed,why);}
}
int main(){try{
    const auto budget=collisionWorkerCount();
    std::vector<int> visits(10007,0);
    const int actual=coverageHostParallelFor(visits.size(),budget,[&](std::size_t lane,std::size_t i){require(lane<static_cast<std::size_t>(budget),"lane budget");++visits[i];});
    require(actual>=1 && actual<=budget,"actual worker count");
    for(auto v:visits)require(v==1,"every candidate exactly once");
    require(coverageHostParallelFor(3,budget,[&](std::size_t lane,std::size_t){require(lane==0,"tiny batch lane");})==1,"tiny batch serial");
    throws([&]{coverageHostParallelFor(visits.size(),budget,[](std::size_t,std::size_t i){if(i==37)throw std::runtime_error("worker failure");});},"worker exception must reach caller");
    std::atomic<int> calls{0};
    throws([&]{coverageHostParallelFor(visits.size(),budget,[&](std::size_t,std::size_t){if(++calls>=100)throw std::runtime_error("cancelled");});},"mid-batch cancellation must fail");
    coverageHostParallelFor(100,budget,[](std::size_t,std::size_t){}); // reusable after worker exception

    const Eigen::Vector3d v=Eigen::Vector3d::UnitZ(),e1=Eigen::Vector3d::UnitX(),e2=Eigen::Vector3d::UnitY();
    std::vector<CoverageHostGrid> grids;
    grids.push_back({0,IndexedSinglePointSeedGrid(v,e1,e2,9,3,.06,.054,.069,3,3,6),Eigen::Quaterniond::Identity()});
    grids.push_back({2,IndexedSinglePointSeedGrid(v,e1,e2,12,3,.06,.057,.063,3,3,3),Eigen::Quaterniond(Eigen::AngleAxisd(.42,Eigen::Vector3d::UnitY()))});
    std::vector<Eigen::Vector3d> targets{{1,2,3},{4,5,6},{-1,.2,.5}};
    const Eigen::Vector3d axis(0,0,-1);
    std::vector<CoverageSeedRecord> reference;
    for(const auto& grid:grids)for(std::size_t i=0;i<grid.seeds.size();++i){
        const auto seed=grid.seeds.at(i);const Eigen::Vector3d desiredAxis=-seed.direction;
        const Eigen::Vector3d sourceAxis=grid.rotation*axis;
        const Eigen::Quaterniond align=Eigen::Quaterniond::FromTwoVectors(sourceAxis,desiredAxis);
        const Eigen::Quaterniond base=(align*grid.rotation).normalized();
        const Eigen::Quaterniond roll(Eigen::AngleAxisd(seed.roll,desiredAxis));
        const Eigen::Quaterniond rotation=(roll*base).normalized();
        Eigen::Isometry3d tcp=Eigen::Isometry3d::Identity();tcp.linear()=rotation.toRotationMatrix();
        tcp.translation()=targets[grid.point]-seed.distance*tcp.linear()*axis;
        reference.push_back({grid.point,seed,tcp});
    }
    // Batches deliberately cross a point-grid boundary and end with a tail.
    const std::size_t batchSize=grids.front().seeds.size()+11;
    std::size_t verified=0;
    for(std::size_t begin=0;begin<reference.size();begin+=batchSize){
        CoverageSeedBatch batch;batch.clear(targets.size());
        const auto count=std::min(batchSize,reference.size()-begin);
        materializeCoverageHostBatch(grids,targets,axis,begin,count,batch,budget);
        require(batch.records.size()==count,"no omitted tail candidate");
        std::vector<std::size_t> counts(targets.size(),0);
        for(std::size_t n=0;n<count;++n){
            const auto& a=batch.records[n];const auto& b=reference[begin+n];
            require(a.pointIndex==b.pointIndex,"candidate order/source identity");
            require(a.seed.direction==b.seed.direction && a.seed.theta==b.seed.theta && a.seed.phi==b.seed.phi && a.seed.distance==b.seed.distance && a.seed.roll==b.seed.roll,"seed exact match");
            require(a.tcp.matrix()==b.tcp.matrix(),"pose exact match");
            require((a.tcp.translation()+a.seed.distance*a.tcp.linear()*axis-targets[a.pointIndex]).norm()<1e-12,"fixed world target");
            ++counts[a.pointIndex];++verified;
        }
        batch.finalize();std::size_t offset=0;
        for(std::size_t point=0;point<counts.size();++point){auto r=batch.range(point);require(r.first==offset && r.second==offset+counts[point],"offsets for sparse source point IDs");offset+=counts[point];}
    }
    require(verified==reference.size(),"complete grid coverage");

    const Eigen::Quaterniond sourceRotation(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitY()));
    const Eigen::Matrix3d rotation = sourceRotation.toRotationMatrix();
    const Eigen::Vector3d toolAxis = rotation * axis;
    for (int i = 0; i < 3; ++i)
        for (double sign : {-1.0, 1.0})
            require(sphericalSearchAxis(rotation, sign * Eigen::Vector3d::Unit(i)).isApprox(-sign * rotation.col(i)),
                "Search axis opposes the configured spray direction in world coordinates");

    const Eigen::Vector3d pole = sphericalSearchAxis(rotation, axis);
    const IndexedSinglePointSeedGrid poleGrid(pole, rotation.col(0), rotation.col(1),
        0, 3, 0.0, -0.012, 0.012, 12, 0, 0);
    const std::vector<CoverageHostGrid> poleGrids{{1, poleGrid, sourceRotation}};
    CoverageSeedBatch poleBatch;
    poleBatch.clear(targets.size());
    materializeCoverageHostBatch(poleGrids, targets, axis, 0, poleGrid.size(), poleBatch, budget);
    require(poleBatch.records.size() == 3, "Sample negative, zero and positive distances on the same axis");
    for (const auto& record : poleBatch.records) {
        require(record.seed.direction.isApprox(-toolAxis) && (record.tcp.linear() * axis).isApprox(toolAxis),
            "All signed distances share the same pole and spray direction");
        require(record.tcp.translation().isApprox(targets[1] - record.seed.distance * toolAxis),
            "The sign of the distance places the TCP on the corresponding side of the target");
    }
    for (double sign : {-1.0, 1.0}) {
        require(sphericalSearchDistance(sign * zeroSprayDistanceToleranceMeters) == 0.0,
            "The zero-distance tolerance includes both boundaries");
        const double outside = sign * 2.0 * zeroSprayDistanceToleranceMeters;
        require(sphericalSearchDistance(outside) == outside, "Preserve resolved signed distances");
    }

    const std::vector<CoverageHostGrid> zeroDistanceGrids{
        {1, IndexedSinglePointSeedGrid(v, e1, e2, 9, 3, 0., 0., 0., 3, 3, 6), Eigen::Quaterniond::Identity()}
    };
    CoverageSeedBatch zeroDistanceBatch;
    zeroDistanceBatch.clear(targets.size());
    const auto zeroDistanceCount = zeroDistanceGrids.front().seeds.size();
    materializeCoverageHostBatch(zeroDistanceGrids, targets, axis, 0, zeroDistanceCount, zeroDistanceBatch, budget);
    require(zeroDistanceBatch.records.size() == zeroDistanceCount && zeroDistanceCount > 1,
        "Zero distance still generates multiple pose candidates");
    const auto& firstRotation = zeroDistanceBatch.records.front().tcp.linear();
    bool rotated = false;
    for (const auto& record : zeroDistanceBatch.records) {
        require(record.seed.distance == 0. && record.tcp.translation() == targets[1],
            "Zero distance keeps each candidate at the workpiece target");
        rotated = rotated || !record.tcp.linear().isApprox(firstRotation);
    }
    require(rotated, "Zero distance candidates vary in orientation");

    CoverageSeedBatch invalid;invalid.clear(targets.size());
    throws([&]{materializeCoverageHostBatch(grids,targets,axis,reference.size(),1,invalid,budget);},"reject range overflow");
    throws([&]{materializeCoverageHostBatch(grids,targets,axis,0,100,invalid,budget,[]{return true;});},"cancel generation must fail");
    CoverageSeedBatch empty;empty.clear(targets.size());
    require(materializeCoverageHostBatch(grids,targets,axis,reference.size(),0,empty,budget)==0 && empty.records.empty(),"empty terminal range");
    std::cout<<"Coverage host parallel tests passed: workers="<<actual<<", candidates="<<verified<<", exact poses/order/targets, cross-grid tails, cancellation and exception propagation.\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

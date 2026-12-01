#include <NativePlanning/ProjectMotionPlanning/ConservativeGeometryMotion.h>
#include <SimulationRuntime/ProjectCollisionRuntime.h>
#include <Collision/CollisionWorld.h>
#include <algorithm>
#include <cmath>
#include <exception>
#include <set>
#include <unordered_map>

namespace rws_native_planning {
namespace {
using namespace collision;
bool rigid(const Transform3& t) {
    return t.matrix().allFinite() &&
        (t.linear().transpose()*t.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-9) &&
        std::abs(t.linear().determinant()-1)<1e-9 &&
        t.matrix().row(3).isApprox(Eigen::RowVector4d(0,0,0,1),1e-9);
}
Aabb worldBox(const CollisionGeometrySetEntry& entry,const Transform3& world) {
    const auto& local=entry.geometry->localAabb();
    const Vec3 center=world*((local.min+local.max)*.5);
    const Vec3 half=world.linear().cwiseAbs()*((local.max-local.min)*.5);
    return {center-half,center+half};
}
double separation(const Aabb& a,const Aabb& b) {
    return (a.min-b.max).cwiseMax(b.min-a.max).cwiseMax(0).norm();
}
}

collision::CollisionStatus makeDetectorMotionSnapshot(
    const simulation_runtime::ProjectCollisionRuntime& runtime,
    const std::string& detectorId,collision::CollisionMotionSnapshot& output,
    std::string& error)
{
    using namespace collision;
    output={};error.clear();
    const auto& detectors=runtime.detectors();
    const auto detector=std::find_if(detectors.begin(),detectors.end(),
        [&](const auto& d){return d.id==detectorId;});
    if(detector==detectors.end() || !detector->enabled || !detector->valid) {
        error="Missing, disabled or invalid collision detector: "+detectorId;
        return CollisionStatus::InvalidInput;
    }
    CollisionMotionSnapshot candidate;
    const auto status=runtime.scene().motionSnapshot(detector->options,candidate,&error);
    if(status!=CollisionStatus::Success) return status;
    std::unordered_map<ObjectID,std::size_t> indices;
    for(std::size_t i=0;i<candidate.objects.size();++i) {
        if(!indices.emplace(candidate.objects[i].key,i).second) {
            error="Duplicate snapshot object ID";return CollisionStatus::InvalidInput;
        }
    }
    // Project detector diagnostics carry the effective pair selection, including
    // attachments represented as environment objects. Do not broaden filters.
    std::set<std::pair<std::size_t,std::size_t>> pairs;
    for(const auto& pair:runtime.pairDiagnostics(detectorId)) if(pair.effective) {
        const auto a=indices.find(pair.first.object),b=indices.find(pair.second.object);
        if(a==indices.end() || b==indices.end() || a->second==b->second) {
            error="Effective detector pair is missing snapshot geometry";
            return CollisionStatus::UnsupportedFeature;
        }
        pairs.emplace(std::min(a->second,b->second),std::max(a->second,b->second));
    }
    if(pairs.empty() || pairs.size()!=runtime.scene().effectiveIncludePairCount(detector->options)) {
        error="Effective motion pair coverage is empty or inconsistent";
        return CollisionStatus::UnsupportedFeature;
    }
    candidate.pairs.assign(pairs.begin(),pairs.end());
    output=std::move(candidate);return CollisionStatus::Success;
}

collision::MotionQueryResult queryConservativeGeometryPath(
    const collision::CollisionMotionSnapshot& snapshot,
    const collision::CollisionPathEvaluator& evaluate,
    const std::vector<double>& speed,const collision::MotionQueryRequest& request)
{
    using namespace collision;
    MotionQueryResult result;result.revision=snapshot.revision;
    result.assurance=MotionAssurance::ConservativeBounded;
    const auto fail=[&](CollisionStatus status,const std::string& message) {
        result.status=status;result.verdict=MotionVerdict::Indeterminate;result.message=message;
        return result;
    };
    if(request.mode!=MotionQueryMode::Conservative || !evaluate || snapshot.pairs.empty() ||
        snapshot.objects.size()!=speed.size() || !std::isfinite(request.clearance) || request.clearance<0 ||
        !std::isfinite(request.numericalTolerance) || request.numericalTolerance<0 ||
        !std::isfinite(request.minParameterSpan) || request.minParameterSpan<=0 || request.minParameterSpan>1)
        return fail(CollisionStatus::InvalidInput,"Invalid conservative motion request or empty pair coverage");
    for(std::size_t i=0;i<speed.size();++i) {
        const auto& e=snapshot.objects[i];
        if(!std::isfinite(speed[i]) || speed[i]<0 || !e.geometry || !e.geometry->valid() ||
            !e.geometry->localAabb().min.allFinite() || !e.geometry->localAabb().max.allFinite() ||
            (e.geometry->localAabb().max-e.geometry->localAabb().min).minCoeff()<0)
            return fail(CollisionStatus::InvalidInput,"Invalid geometry or any-point speed bound");
    }
    for(const auto& pair:snapshot.pairs)
        if(pair.first>=speed.size() || pair.second>=speed.size() || pair.first==pair.second ||
            !std::isfinite(speed[pair.first]+speed[pair.second]))
            return fail(CollisionStatus::InvalidInput,"Invalid snapshot pair or combined speed bound");
    struct Interval {double lo,hi;};
    std::vector<Interval> pending{{0,1}};
    try {
        std::unique_ptr<CollisionWorld> distanceWorld;
        std::vector<CollisionObjectPtr> distanceObjects;
        while(!pending.empty()) {
            const auto interval=pending.back();pending.pop_back();
            result.unresolvedBegin=interval.lo;result.unresolvedEnd=interval.hi;
            if(request.cancelled && request.cancelled()) return fail(CollisionStatus::Success,"Motion query cancelled");
            if(result.evaluations>=request.maxEvaluations) return fail(CollisionStatus::Success,"Motion evaluation budget exhausted");
            const double middle=interval.lo+(interval.hi-interval.lo)*.5;
            std::vector<Transform3> world;std::string error;
            ++result.evaluations;++result.intervals;
            if(!evaluate(middle,world,error)) return fail(CollisionStatus::BackendError,"Path evaluation failed: "+error);
            if(world.size()!=snapshot.objects.size() ||
                std::any_of(world.begin(),world.end(),[](const auto& t){return !rigid(t);}))
                return fail(CollisionStatus::InvalidInput,"Path evaluator returned invalid transforms");
            std::vector<Aabb> boxes;boxes.reserve(world.size());
            for(std::size_t i=0;i<world.size();++i) {
                boxes.push_back(worldBox(snapshot.objects[i],world[i]));
                if(!boxes.back().min.allFinite() || !boxes.back().max.allFinite())
                    return fail(CollisionStatus::InvalidInput,"World bounds overflow");
            }
            bool certified=true;
            bool distanceTransformsUpdated=false;
            for(const auto& pair:snapshot.pairs) {
                if(request.cancelled && request.cancelled()) return fail(CollisionStatus::Success,"Motion query cancelled");
                const double displacement=(speed[pair.first]+speed[pair.second])*(interval.hi-interval.lo)*.5;
                const double threshold=request.clearance+displacement+request.numericalTolerance;
                if(!std::isfinite(threshold)) return fail(CollisionStatus::InvalidInput,"Motion separation bound overflow");
                const double boxDistance=separation(boxes[pair.first],boxes[pair.second]);
                if(!std::isfinite(boxDistance)) return fail(CollisionStatus::InvalidInput,"World separation bound overflow");
                if(boxDistance>threshold) continue;
                if(result.pairTests>=request.maxPairTests) return fail(CollisionStatus::Success,"Geometry pair budget exhausted");
                const auto& a=snapshot.objects[pair.first];const auto& b=snapshot.objects[pair.second];
                if(!(a.group&b.mask) || !(b.group&a.mask))
                    return fail(CollisionStatus::UnsupportedFeature,"Effective pair was excluded by geometry masks");
                // Reuse one FCL world for this immutable query. Rebuilding mesh
                // backends for every subdivision makes exact distance prohibitive.
                if(!distanceWorld) {
                    if(!CollisionWorld::isBackendAvailable(CollisionBackendType::Fcl))
                        return fail(CollisionStatus::UnsupportedFeature,"FCL distance backend unavailable");
                    CollisionWorldConfig config;config.backend=CollisionBackendType::Fcl;
                    distanceWorld=std::make_unique<CollisionWorld>(config);
                    for(std::size_t i=0;i<snapshot.objects.size();++i) {
                        auto object=std::make_shared<CollisionObject>(i+1,snapshot.objects[i].geometry);
                        if(distanceWorld->tryAddObject(object,&error)!=CollisionStatus::Success)
                            return fail(CollisionStatus::BackendError,"Cannot prepare FCL object: "+error);
                        distanceObjects.push_back(std::move(object));
                    }
                }
                if(!distanceTransformsUpdated) {
                    for(std::size_t i=0;i<world.size();++i) distanceObjects[i]->setTransform(world[i]);
                    distanceWorld->update();distanceTransformsUpdated=true;
                }
                CollisionQueryOptions options;options.filterByGeometryRole=false;options.filterEnvironmentByGeometryRole=false;
                options.enableContacts=false;options.enableNearestPoints=false;
                CollisionResult measured;
                const double distance=distanceWorld->distance(distanceObjects[pair.first],distanceObjects[pair.second],options,measured);
                ++result.pairTests;
                if(request.cancelled && request.cancelled()) return fail(CollisionStatus::Success,"Motion query cancelled");
                if(measured.status!=CollisionStatus::Success || !std::isfinite(distance) ||
                    distance==std::numeric_limits<double>::max())
                    return fail(measured.status==CollisionStatus::Success?CollisionStatus::UnsupportedFeature:measured.status,
                        "Incomplete geometry distance coverage: "+measured.message);
                if(measured.collision || distance<=request.clearance) {
                    result.verdict=MotionVerdict::Collision;result.hitParameter=middle;
                    result.hit.keyA=a.key;result.hit.keyB=b.key;result.hit.infoA=a.info;result.hit.infoB=b.info;
                    result.hit.detail=measured;
                    result.hit.detail.nearestObjectA=a.info.object;result.hit.detail.nearestObjectB=b.info.object;
                    result.hit.detail.nearestInfoA=a.info;result.hit.detail.nearestInfoB=b.info;
                    result.message="Geometry collision or clearance violation at evaluated parameter; not first TOI";
                    return result;
                }
                // Distance is 1-Lipschitz in each object's maximum point motion.
                // A measured safe point alone is never a whole-interval proof.
                if(distance<=threshold) certified=false;
            }
            if(!certified) {
                if(interval.hi-interval.lo<=request.minParameterSpan || middle<=interval.lo || middle>=interval.hi)
                    return fail(CollisionStatus::Success,"Interval unresolved at parameter tolerance");
                pending.push_back({middle,interval.hi});pending.push_back({interval.lo,middle});
            }
        }
        if(request.cancelled && request.cancelled()) return fail(CollisionStatus::Success,"Motion query cancelled");
    } catch(const std::exception& e) {return fail(CollisionStatus::BackendError,e.what());}
    catch(...) {return fail(CollisionStatus::BackendError,"Unexpected path evaluator/backend error");}
    result.verdict=MotionVerdict::Clear;result.unresolvedBegin=result.unresolvedEnd=0;
    result.message="Whole interval certified by geometry separation and any-point motion bounds";
    return result;
}
}

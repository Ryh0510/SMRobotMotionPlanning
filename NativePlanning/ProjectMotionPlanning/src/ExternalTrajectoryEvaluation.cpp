#include "IndexedSinglePointSeedGrid.h"
#include "CoverageHostParallel.h"
#include "NativeBatchMemoryBudget.h"
#include "LocalSearchProbe.h"
#include "ReadyIkBatch.h"
#include <cstring>
#include <NativePlanning/ProjectMotionPlanning/ExternalValidationSampling.h>
#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include "CudaSeedSolver.h"
#include "DenseIkAcceptance.h"
#include "RepresentativeIkSelection.h"
#include "CandidateSafetyStatus.h"
#include "ClearanceRepairPolicy.h"
#include "CollisionPoseSelection.h"
#include <NativePlanning/MotionPlanningCore/ModelTcpJacobian.h>
#include <NativePlanning/ProjectMotionPlanning/ExternalTrajectoryEvaluation.h>
#include <SprayTrajectoryCore/FanucKinematics/FanucTrajectoryInterpolator.h>
#include <NativePlanning/ProjectMotionPlanning/CdfQpTrajectoryRepair.h>
#include <Eigen/SVD>
#include "PointSearchPopulation.h"
#include "PointSearchRrt.h"
#include "CollisionGeneticPopulation.h"
#include "CdfQueryBatch.h"
#include "CollisionWorkerBudget.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <set>
#include <map>
#include <stdexcept>
#include <future>
#include <atomic>
#include <mutex>

#include <thread>
#include <tuple>
#include "PosePreference.h"
#include "FanucBranchFilter.h"
#include "M710WristBranchCompletion.h"
#include "SinglePointSeedGrid.h"
#include "SinglePointCoverageBatch.h"
#include <NativePlanning/ProjectMotionPlanning/ModelChainKinematics.h>
#include <ik_geo/ik_geo.h>

namespace rws_native_planning
{
    namespace
    {
        class PlanningTimingReporter {
        public:
            using Emit = std::function<void(const std::string&)>;
            explicit PlanningTimingReporter(Emit emit)
                : emit_(std::move(emit)), totalStarted_(std::chrono::steady_clock::now()), phaseStarted_(totalStarted_)
            {
                worker_=std::thread([this]() {
                    while(!stop_.load(std::memory_order_relaxed)) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(500));
                        if(stop_.load(std::memory_order_relaxed))break;
                        std::string phase; double phaseSeconds=0.,totalSeconds=0.;
                        {
                            std::lock_guard<std::mutex> lock(mutex_);
                            phase=phase_;
                            const auto now=std::chrono::steady_clock::now();
                            phaseSeconds=std::chrono::duration<double>(now-phaseStarted_).count();
                            totalSeconds=std::chrono::duration<double>(now-totalStarted_).count();
                        }
                        if(emit_)emit_(nlohmann::json{{"type","operation_timing_snapshot"},{"phase",phase},
                            {"phase_seconds",phaseSeconds},{"total_seconds",totalSeconds},{"source","native_timing_thread"}}.dump());
                    }
                });
            }
            ~PlanningTimingReporter() {
                stop_.store(true,std::memory_order_relaxed);
                if(worker_.joinable())worker_.join();
            }
            void setPhase(const char* phase) {
                std::lock_guard<std::mutex> lock(mutex_);
                phase_=phase?phase:"unknown";
                phaseStarted_=std::chrono::steady_clock::now();
            }
        private:
            Emit emit_;
            std::atomic<bool> stop_{false};
            std::mutex mutex_;
            std::thread worker_;
            std::string phase_="startup";
            std::chrono::steady_clock::time_point totalStarted_,phaseStarted_;
        };
        struct ReusablePlanningResources {
            std::unique_ptr<ProjectPlanningSceneSnapshot> scene;
            std::unique_ptr<detail::CdfQueryBatch> queries;
            int collisionWorkerBudget = 0;
        };
        bool rigid(const Eigen::Isometry3d& t)
        {
            return t.matrix().allFinite() &&
                (t.linear().transpose()*t.linear()).isApprox(Eigen::Matrix3d::Identity(), 1e-8) &&
                std::abs(t.linear().determinant()-1.0) < 1e-8 &&
                t.matrix().row(3).isApprox(Eigen::RowVector4d(0,0,0,1), 1e-8);
        }
        Eigen::Isometry3d transform(const simulation_project::TransformDesc& p)
        {
            Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
            t.translation() = Eigen::Vector3d(p.x,p.y,p.z);
            t.linear() = (Eigen::AngleAxisd(p.yaw,Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(p.pitch,Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(p.roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
            return t;
        }
    }

    ExternalTrajectoryEvaluationResult ProjectExternalTrajectoryEvaluator::evaluate(
        const simulation_project::ProjectDocument& document, const std::filesystem::path& basePath,
        const ExternalTrajectoryEvaluationRequest& request)
    {
        ExternalTrajectoryEvaluationResult result;
        // Timing snapshots and solver events can reach the same consumer concurrently.
        std::mutex progressMutex;
        const auto emitProgress = [&](const std::string& payload) {
            if(!request.progress) return;
            std::lock_guard<std::mutex> lock(progressMutex);
            try { request.progress(payload); }
            catch(const std::bad_function_call&) { throw std::runtime_error("progress callback bad_function_call"); }
        };
        struct InvalidateOnError {
            const ExternalTrajectoryEvaluationRequest& request;
            const ExternalTrajectoryEvaluationResult& result;
            ~InvalidateOnError(){
                const bool error=result.cancelled || (request.cancelled && request.cancelled()) ||
                    std::any_of(result.diagnostics.begin(),result.diagnostics.end(),[](const auto& d){
                        return d.code=="evaluation_failed" || d.code=="cancelled" || d.code.rfind("invalid_",0)==0;
                    });
                if(error && request.candidateCache){std::lock_guard<std::mutex> lock(request.candidateCache->mutex);request.candidateCache->passed.clear();request.candidateCache->ik.clear();request.candidateCache->context.clear();}
            }
        } invalidate{request,result};
        // The interval scan owns dense sampling in native code.  Re-enter the
        // regular evaluator with a bounded independent-point request, then
        // reduce the result to per-edge states before crossing the bridge.
        if(request.nativeIntervalScan) {
            const auto started=std::chrono::steady_clock::now();
            if(request.intervalSpacing<=0.0 || !std::isfinite(request.intervalSpacing) ||
               request.plan.cartesianControlPoints.points.size()<2) {
                result.diagnostics.push_back({"invalid_interval_scan","Native interval scan requires at least two points and a positive spacing."});
                return result;
            }
            ExternalTrajectoryEvaluationRequest dense=request;
            dense.nativeIntervalScan=false;
            dense.denseIntervalValidation=true;
            dense.controlPointsOnly=true;
            dense.independentPointsOnly=true;
            dense.sparseCollisionOnly=true;
            // Verification keeps each interpolated pose fixed. Do not inherit
            // the endpoint optimizer's geometric coverage/search mode.
            dense.singlePointCoverage=false;
            dense.returnCandidates=true;
            dense.compactTransport=true;
            dense.pointSearchAttempts=0;
            dense.pointSearchInitialSeeds.clear();
            // Interval verification uses deterministic, pose-independent seeds.
            // Original-point joint solutions are deliberately excluded.
            dense.ik.seedCount=request.intervalIkSeedCount-1;
            dense.ik.maxCandidatesPerPoint=8;
            dense.candidateCache.reset();
            dense.plan.cartesianControlPoints.points.clear();
            dense.sprayTargets.clear(); dense.sprayDistances.clear(); dense.pointTypes.clear();
            dense.pointSearchOriginalDistances.clear();
            dense.pointSearchMinDistances.clear(); dense.pointSearchMaxDistances.clear();
            dense.pointSearchMaximumClearances.clear();
            dense.effectiveMotions.clear(); dense.transitionCenters.clear();
            std::vector<std::size_t> edgeOf;
            const auto& source=request.plan.cartesianControlPoints.points;
            std::size_t previousTrialStart=0;
            for(auto start:request.intervalTrialStarts) {
                if(start<=previousTrialStart || start-previousTrialStart<2 || start>=source.size()-1)
                    throw std::invalid_argument("Invalid candidate-pool trial boundaries");
                previousTrialStart=start;
            }
            auto nextTrialStart=request.intervalTrialStarts.begin();
            std::size_t skippedTrialConnectorSamples=0;
            // Dense IK is defined by the interpolated TCP pose alone.  Do not
            // carry original-point joint solutions into this phase: doing so
            // selects different IK branches when the upstream point optimizer
            // changes, even though the Cartesian path is identical.
            dense.ik.neighbourSeeds.clear();
            const bool cntReview=!request.cntReviewArrivals.empty();
            if(cntReview) {
                if(request.cntReviewArrivals.size()!=source.size() || !request.nativeGpuIk ||
                    request.minimumClearanceEnabled || request.minimumClearance>0.)
                    throw std::invalid_argument("Invalid CNTv2 collision review settings");
                std::vector<std::size_t> boundaries{0};
                boundaries.insert(boundaries.end(),request.intervalTrialStarts.begin(),request.intervalTrialStarts.end());
                boundaries.push_back(source.size());
                double nextStart=source.front().time;
                for(std::size_t trial=0;trial+1<boundaries.size();++trial) {
                    const auto first=boundaries[trial], end=boundaries[trial+1];
                    spraytrajectory::SprayTrajectory path;
                    auto& points=path.segments.emplace_back().points;
                    points.reserve(end-first);
                    for(auto index=first;index<end;++index) {
                        const auto& arrival=request.cntReviewArrivals[index];
                        auto& point=points.emplace_back();
                        point.tcpPose=source[index].tcpPose;
                        point.time=source[index].time-source[first].time;
                        point.velocity=arrival.speedMps;
                        point.cntValue=arrival.cnt;
                        point.isFineTermination=arrival.fine;
                        point.isJointMove=arrival.joint;
                        point.accPercent=arrival.acc;
                    }
                    std::vector<std::size_t> frameEdges;
                    const auto frames=spraytrajectory::interpolateFanucCntV2(path,{},request.cancelled,&frameEdges);
                    for(std::size_t index=0;index<frames.size();++index) {
                        const auto& frame=frames[index];
                        const auto edge=first+std::min(frameEdges[index],end-first-2);
                        auto sample=source[edge];
                        sample.time=nextStart+frame.time;
                        sample.tcpPose=frame.tcpPose;
                        dense.plan.cartesianControlPoints.points.push_back(sample);
                        edgeOf.push_back(edge);
                        if(!request.effectiveMotions.empty())
                            dense.effectiveMotions.push_back(request.effectiveMotions[edge+1]);
                    }
                    nextStart+=frames.back().time+.004;
                }
            } else {
            for(std::size_t edge=0;edge+1<source.size();++edge) {
                const auto& a=source[edge]; const auto& b=source[edge+1];
                const double length=(b.tcpPose.translation()-a.tcpPose.translation()).norm();
                auto count=std::max<std::size_t>(1,static_cast<std::size_t>(std::ceil(length/request.intervalSpacing)));
                if(nextTrialStart!=request.intervalTrialStarts.end() && *nextTrialStart==edge+1) {
                    ++nextTrialStart;skippedTrialConnectorSamples+=count-1;
                    // Keep the terminal pose at its existing slot; do not sample the gap.
                    count=1;
                }
                for(std::size_t sample=0;sample<count;++sample) {
                    const double f=static_cast<double>(sample)/static_cast<double>(count);
                    robottrajectory::TimedCartesianPoint p=a;
                    p.time=a.time+f*(b.time-a.time);
                    p.tcpPose.translation()=(1.0-f)*a.tcpPose.translation()+f*b.tcpPose.translation();
                    Eigen::Quaterniond qa(a.tcpPose.linear()), qb(b.tcpPose.linear());
                    p.tcpPose.linear()=qa.slerp(f,qb).normalized().toRotationMatrix();
                    dense.plan.cartesianControlPoints.points.push_back(p); edgeOf.push_back(edge);
                    if(edge<request.sprayTargets.size() && edge+1<request.sprayTargets.size()) {
                        const double d=(edge+1<request.sprayDistances.size())
                            ? (1.0-f)*request.sprayDistances[edge]+f*request.sprayDistances[edge+1] : 0.0;
                        dense.sprayDistances.push_back(d);
                        Eigen::Vector3d target=(1.0-f)*request.sprayTargets[edge]+f*request.sprayTargets[edge+1];
                        if(request.deriveInterpolatedSprayTargets)
                            target=(p.tcpPose.translation()+d*p.tcpPose.linear()*request.sprayAxis).eval();
                        dense.sprayTargets.push_back(target);
                    }
                    if(!request.pointTypes.empty()) dense.pointTypes.push_back(request.pointTypes[edge]);
                    if(!request.effectiveMotions.empty()) dense.effectiveMotions.push_back(request.effectiveMotions[edge]);
                    if(!request.transitionCenters.empty()) dense.transitionCenters.push_back((1.0-f)*request.transitionCenters[edge]+f*request.transitionCenters[edge+1]);
                }
            }
            dense.plan.cartesianControlPoints.points.push_back(source.back());
            edgeOf.push_back(source.size()-2);
            if(!request.sprayTargets.empty()) {
                const double d=request.sprayDistances.empty()?0.0:request.sprayDistances.back();
                dense.sprayDistances.push_back(d);
                Eigen::Vector3d target=request.sprayTargets.back();
                if(request.deriveInterpolatedSprayTargets)
                    target=(source.back().tcpPose.translation()+d*source.back().tcpPose.linear()*request.sprayAxis).eval();
                dense.sprayTargets.push_back(target);
            }
            if(!request.pointTypes.empty()) dense.pointTypes.push_back(request.pointTypes.back());
            if(!request.effectiveMotions.empty()) dense.effectiveMotions.push_back(request.effectiveMotions.back());
            if(!request.transitionCenters.empty()) dense.transitionCenters.push_back(request.transitionCenters.back());
            }
            std::vector<std::string> events;
            std::size_t liveGpuCalls=0, liveGpuSeeds=0, liveOpenmpWorkers=0;
            const auto downstream=dense.progress;
            dense.progress=[&](const std::string& event){
                events.push_back(event);
                if(downstream)downstream(event);
                try {
                    const auto e=nlohmann::json::parse(event);
                    const auto type=e.value("type",std::string());
                    if(type=="acceleration_profile") {
                        liveGpuCalls=e.value("gpu_calls",liveGpuCalls);
                        liveGpuSeeds=e.value("gpu_seeds",liveGpuSeeds);
                    } else if(type=="collision_engine_ready") {
                        liveOpenmpWorkers=e.value("workers",liveOpenmpWorkers);
                    }
                    // Dense interval scans publish one final summary only.
                } catch(...) {
                    // Progress telemetry is best-effort and must never affect
                    // the native evaluation path.
                }
            };
            if(request.progress)emitProgress(nlohmann::json{
                {"type","interval_scan_progress"},{"stage","interval_scan"},
                {"checked",std::size_t(0)},{"total",edgeOf.size()},
                {"gpu_calls",std::size_t(0)},{"gpu_seeds",std::size_t(0)},
                {"openmp_workers",std::size_t(0)}}.dump());
            const double interpolationSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
            const auto denseResult=evaluate(document,basePath,dense);
            std::vector<std::string> states;
            states.reserve(edgeOf.size());
            std::vector<nlohmann::json> ranges;
            std::vector<nlohmann::json> unresolvedRanges;
            std::size_t safe=0,collision=0,unknown=0;
            std::size_t unavailableIk=0;
            std::size_t noIkRoots=0,allRootsRejected=0,collisionRejected=0,ikFailedSamples=0;
            nlohmann::json jointSamples=nlohmann::json::array();
            std::vector<double> previousJoints;
            double maximumSampleJointDelta=0.;
            double minimumSafeClearance=std::numeric_limits<double>::infinity();
            double maximumAcceptedPositionError=0.,maximumAcceptedOrientationError=0.;
            std::size_t approximateSamples=0,fallbackSamples=0;
            std::vector<detail::ClearanceRepairMetrics> edgeMetrics(source.size()-1);
            nlohmann::json acceleration={{"gpu_calls",0},{"gpu_seeds",0},{"openmp_workers",0}};
            for(const auto& event:events)try { auto e=nlohmann::json::parse(event); if(e.value("type","")=="acceleration_profile") { acceleration["gpu_calls"]=e.value("gpu_calls",0); acceleration["gpu_seeds"]=e.value("gpu_seeds",0); } if(e.value("type","")=="collision_engine_ready") acceleration["openmp_workers"]=e.value("workers",0); } catch(...) {}
            for(std::size_t i=0;i<edgeOf.size();++i) {
                std::string state="unknown";
                if(i<denseResult.candidateLayers.size()) {
                    const auto& layer=denseResult.candidateLayers[i];
                    bool hasSafe=false,hasCollision=false,hasUnknown=false,hasIk=false,hasClearance=false,hasBaffle=false;
                    double collisionFreeMinimum=std::numeric_limits<double>::infinity();
                    for(std::size_t j=0;j<layer.candidates.size();++j) {
                        const bool checked=i<denseResult.candidateRejections.size() && j<denseResult.candidateRejections[i].size();
                        const auto reason=checked?denseResult.candidateRejections[i][j]:std::string("not_checked");
                        const bool ikValid=i<denseResult.candidateIkValid.size() &&
                            j<denseResult.candidateIkValid[i].size() && denseResult.candidateIkValid[i][j];
                        hasIk=hasIk || ikValid;
                        if(!ikValid)continue;
                        const double distance=i<denseResult.candidateDistances.size() && j<denseResult.candidateDistances[i].size()?
                            denseResult.candidateDistances[i][j]:std::numeric_limits<double>::quiet_NaN();
                        if(checked && (reason.empty() || detail::clearanceOnlyRejection(reason,distance)) && std::isfinite(distance))
                            collisionFreeMinimum=std::min(collisionFreeMinimum,distance);
                        if(detail::clearanceOnlyRejection(reason,distance)) {
                            hasClearance=true;hasBaffle=hasBaffle || reason=="virtual_baffle_clearance_violation";
                        }
                        if(checked && reason.empty())hasSafe=true;
                        else if(detail::collisionSafetyRejection(reason,distance))hasCollision=true;
                        else hasUnknown=true;
                    }
                    // A missing root is a numerical IK failure, not evidence
                    // of geometric collision. Keep it separate so interval
                    // statistics do not turn solver misses into collisions.
                    if(!hasIk) { ++noIkRoots; ++ikFailedSamples; state="ik_failed"; }
                    else if(!hasSafe) {
                        ++allRootsRejected;
                        if(hasUnknown)state="unknown";
                        else if(hasCollision) ++collisionRejected;
                        else { hasUnknown=true; state="unknown"; }
                    }
                    if(hasSafe) state="safe";
                    else if(state!="ik_failed" && !hasUnknown) state="collision";
                    auto& metric=edgeMetrics[edgeOf[i]];
                    if(state=="ik_failed")++metric.ik;
                    else if(state=="unknown")++metric.unknown;
                    else if(state=="collision" && !hasClearance)++metric.collision;
                    else {
                        metric.minimum=std::min(metric.minimum,collisionFreeMinimum);
                        if(!hasSafe && hasClearance){++metric.insufficient;if(hasBaffle)++metric.baffle;}
                    }
                } else {
                    ++unavailableIk; ++ikFailedSamples; ++edgeMetrics[edgeOf[i]].ik;
                    state="ik_failed";
                }
                states.push_back(state);
                if(i<denseResult.candidateLayers.size()) {
                    const auto& layer=denseResult.candidateLayers[i];
                    const CartesianIkCandidate* selected=nullptr;
                    double best=std::numeric_limits<double>::infinity();
                    for(std::size_t c=0;c<layer.candidates.size();++c) {
                        if(state=="safe" && (i>=denseResult.candidateRejections.size() ||
                           c>=denseResult.candidateRejections[i].size() || !denseResult.candidateRejections[i][c].empty()))continue;
                        const auto& candidate=layer.candidates[c];
                        double delta=0.;
                        if(!previousJoints.empty()) {
                            if(candidate.joints.size()!=previousJoints.size())continue;
                            for(std::size_t j=0;j<previousJoints.size();++j)
                                delta=std::max(delta,std::abs(candidate.joints[j]-previousJoints[j]));
                        }
                        if(delta<best){best=delta;selected=&candidate;}
                    }
                    if(selected) {
                        if(state=="safe") {
                            maximumAcceptedPositionError=std::max(maximumAcceptedPositionError,selected->positionError);
                            maximumAcceptedOrientationError=std::max(maximumAcceptedOrientationError,selected->orientationError);
                            if(selected->positionError>request.ik.positionTolerance || selected->orientationError>request.ik.orientationTolerance)++approximateSamples;
                            if(selected->positionError>.002 || selected->orientationError>.002)++fallbackSamples;
                        }
                        const auto selectedIndex=static_cast<std::size_t>(selected-layer.candidates.data());
                        if(state=="safe" && i<denseResult.candidateDistances.size() && selectedIndex<denseResult.candidateDistances[i].size()) {
                            const double gap=denseResult.candidateDistances[i][selectedIndex];
                            if(std::isfinite(gap))minimumSafeClearance=std::min(minimumSafeClearance,gap);
                        }
                        maximumSampleJointDelta=std::max(maximumSampleJointDelta,best);
                        previousJoints=selected->joints;
                        jointSamples.push_back({{"sample_index",i},{"edge_index",edgeOf[i]},
                            {"time_s",layer.time},{"state",state},{"q_rad",selected->joints}});
                    }
                }
                if(state=="safe")++safe; else if(state=="collision")++collision; else ++unknown;
            }
            std::size_t safeIntervals=0,collisionIntervals=0,unknownIntervals=0;
            std::vector<std::vector<std::size_t>> sampleIndices(source.size()-1);
            for(std::size_t i=0;i<states.size();++i)sampleIndices[edgeOf[i]].push_back(i);
            for(std::size_t edge=0;edge+1<source.size();++edge) {
                const auto& indices=sampleIndices[edge];
                std::vector<std::string> local;
                for(auto i:indices)local.push_back(states[i]);
                if(local.empty()) continue;
                const bool hasUnknown=std::find(local.begin(),local.end(),"unknown")!=local.end() ||
                    std::find(local.begin(),local.end(),"ik_failed")!=local.end();
                const bool hasCollision=std::find(local.begin(),local.end(),"collision")!=local.end();
                if(hasUnknown) ++unknownIntervals; else if(hasCollision) ++collisionIntervals; else ++safeIntervals;
                std::size_t begin=std::numeric_limits<std::size_t>::max();
                for(std::size_t i=0;i<local.size();++i) {
                    if(local[i]=="collision" && begin==std::numeric_limits<std::size_t>::max()) begin=i;
                    if((local[i]!="collision" || i+1==local.size()) && begin!=std::numeric_limits<std::size_t>::max()) {
                        const auto end=(local[i]=="collision" && i+1==local.size())?i:i-1;
                        nlohmann::json range={{"edge_index",edge},{"start_sample",begin},{"end_sample",end}};
                        if(cntReview) {
                            const auto& frames=dense.plan.cartesianControlPoints.points;
                            range["start_time_s"]=frames[indices[begin]].time;
                            range["end_time_s"]=frames[indices[end]].time;
                            range["start_frame"]=indices[begin];
                            range["end_frame"]=indices[end];
                        }
                        ranges.push_back(std::move(range)); begin=std::numeric_limits<std::size_t>::max();
                    }
                }
                begin=std::numeric_limits<std::size_t>::max();
                for(std::size_t i=0;i<local.size();++i) {
                    if(local[i]!="safe" && begin==std::numeric_limits<std::size_t>::max())begin=i;
                    if((local[i]=="safe" || i+1==local.size()) && begin!=std::numeric_limits<std::size_t>::max()) {
                        const auto end=(local[i]!="safe" && i+1==local.size())?i:i-1;
                        unresolvedRanges.push_back({{"edge_index",edge},{"start_sample",begin},{"end_sample",end}});
                        begin=std::numeric_limits<std::size_t>::max();
                    }
                }
            }
            if(request.progress)emitProgress(nlohmann::json{{"type","interval_scan_progress"},{"stage","interval_scan"},{"checked",edgeOf.size()},{"total",edgeOf.size()},{"gpu_calls",acceleration["gpu_calls"]},{"gpu_seeds",acceleration["gpu_seeds"]},{"openmp_workers",acceleration["openmp_workers"]}}.dump());
            result.nativeIntervalScanJson=nlohmann::json{{"original_points",source.size()},{"dense_points",edgeOf.size()},{"safe_intervals",safeIntervals},{"collision_intervals",collisionIntervals},{"unknown_intervals",unknownIntervals},{"collision_ranges",ranges},{"timing",{{"interpolation_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},{"gpu_ik_seconds",0.0},{"openmp_collision_seconds",0.0},{"native_total_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}}},{"acceleration",acceleration}}.dump();
            auto intervalReport=nlohmann::json::parse(result.nativeIntervalScanJson);
            if(cntReview) {
                intervalReport["sampling_mode"]="cnt_v2";
                intervalReport["frame_period_s"]=.004;
                intervalReport["itp_period_s"]=.008;
                intervalReport["minimum_clearance_enabled"]=false;
                intervalReport["collision_detector_ids"]=request.collisionDetectorIds;
            }
            if(!request.intervalTrialStarts.empty()) {
                intervalReport["trial_connector_count"]=request.intervalTrialStarts.size();
                intervalReport["skipped_trial_connector_samples"]=skippedTrialConnectorSamples;
            }
            intervalReport["unresolved_ranges"]=unresolvedRanges;
            detail::ClearanceRepairMetrics totalMetrics;
            intervalReport["edge_safety_metrics"]=nlohmann::json::array();
            for(const auto& metric:edgeMetrics){totalMetrics.add(metric);intervalReport["edge_safety_metrics"].push_back(metric.json());}
            intervalReport.update(totalMetrics.json());
            intervalReport["minimum_safe_clearance_m"]=std::isfinite(minimumSafeClearance)?nlohmann::json(minimumSafeClearance):nlohmann::json();
            nlohmann::json rejectionCounts=nlohmann::json::object();
            for(const auto& layer:denseResult.candidateRejections)for(const auto& reason:layer)if(!reason.empty())
                rejectionCounts[reason]=rejectionCounts.value(reason,std::size_t(0))+1;
            intervalReport["rejection_counts"]=rejectionCounts;
            double gpuSeconds=0.,collisionSeconds=0.;
            for(const auto& event:events)try {
                const auto e=nlohmann::json::parse(event);
                if(e.value("type","")=="acceleration_profile") {
                    intervalReport["acceleration"]=e;
                    intervalReport["acceleration"]["openmp_workers"]=acceleration["openmp_workers"];
                    gpuSeconds+=e.value("upload_workspace_pack_s",0.)+e.value("launch_sync_s",0.)+e.value("download_s",0.);
                }
                if(e.value("type","")=="operation_timing" && e.value("operation","")=="collision_clearance_batch")collisionSeconds+=e.value("seconds",0.);
            } catch(const nlohmann::json::exception&) {}
            intervalReport["timing"]["interpolation_seconds"]=interpolationSeconds;
            intervalReport["timing"]["gpu_ik_seconds"]=gpuSeconds;
            intervalReport["timing"]["openmp_collision_seconds"]=collisionSeconds;
            intervalReport["safe_samples"]=safe;
            intervalReport["collision_samples"]=collision;
            intervalReport["unknown_samples"]=unknown-ikFailedSamples;
            intervalReport["ik_failed_samples"]=ikFailedSamples;
            intervalReport["ik_acceptance"]={{"policy","exact_first_frozen_gpu_engineering_fallback"},
                {"preferred_position_m",.002},{"preferred_orientation_rad",.002},
                {"approximate_position_limit_m",.02},{"approximate_orientation_limit_rad",.02},
                {"refinement_iterations_per_seed",1000},{"refinement_retry_seeds_per_pose",64},
                {"last_resort_seeds_per_pose",4096},{"fallback_safe_samples",fallbackSamples},
                {"approximate_safe_samples",approximateSamples},{"maximum_accepted_position_error_m",maximumAcceptedPositionError},
                {"maximum_accepted_orientation_error_rad",maximumAcceptedOrientationError}};
            intervalReport["joint_samples"]=std::move(jointSamples);
            intervalReport["maximum_sample_joint_delta_rad"]=maximumSampleJointDelta;
            intervalReport["joint_selection_scope"]="nearest_previous_checked_root; joint_jump_limits_not_evaluated";
            result.nativeIntervalScanJson=intervalReport.dump();
            result.success=denseResult.success; result.cancelled=denseResult.cancelled;
            result.diagnostics=denseResult.diagnostics;
            result.diagnostics.push_back({"interval_ik_status",
                nlohmann::json{{"no_gpu_ik_roots",noIkRoots},{"all_roots_rejected",allRootsRejected},
                    {"all_roots_rejected_by_collision",collisionRejected},{"total_no_accepted_candidate",unavailableIk},
                    {"ik_failed_samples",ikFailedSamples},{"classification","ik_failed_separate_from_collision"}}.dump()});
            return result;
        }
        if(request.collisionEndpointCoverage) {
            const auto started=std::chrono::steady_clock::now();
            const auto& source=request.plan.cartesianControlPoints.points;
            ExternalTrajectoryEvaluationRequest endpoint=request;
            endpoint.collisionEndpointCoverage=false;
            endpoint.collisionEndpointCoverageOnly=true;
            endpoint.collisionEndpointIndices.clear();
            endpoint.collisionEndpointSegments.clear();
            endpoint.nativeIntervalScan=false;
            endpoint.controlPointsOnly=true;
            endpoint.independentPointsOnly=true;
            endpoint.returnCandidates=true;
            endpoint.compactTransport=true;
            endpoint.singlePointCoverage=true;
            endpoint.nativeGpuIk=true;
            endpoint.pointSearchAttempts=0;
            endpoint.pointSearchInitialSeeds.clear();
            endpoint.pointSearchSourceIndices.clear();
            endpoint.pointSearchPreviousJoints.clear();
            endpoint.pointSearchOriginalDistances.clear();
            endpoint.pointSearchReferenceDelta.clear();
            endpoint.pointSearchAttemptLimits.clear();
            endpoint.flangeSafetyConeAxes.clear();
            endpoint.transitionAxisRanges=Eigen::Vector3d::Constant(-1);
            endpoint.transitionCenters.clear();
            endpoint.effectiveMotions.clear();
            endpoint.plan.cartesianControlPoints.points.clear();
            endpoint.sprayTargets.clear(); endpoint.sprayDistances.clear(); endpoint.pointTypes.clear();
            endpoint.pointSearchMinDistances.clear(); endpoint.pointSearchMaxDistances.clear();
            std::vector<std::size_t> endpointSource;
            for(const auto index:request.collisionEndpointIndices) {
                if(index>=source.size()) { result.diagnostics.push_back({"invalid_collision_endpoint","Endpoint index outside source trajectory."}); return result; }
                endpointSource.push_back(index);
                endpoint.plan.cartesianControlPoints.points.push_back(source[index]);
                if(index<request.sprayTargets.size()) endpoint.sprayTargets.push_back(request.sprayTargets[index]);
                if(index<request.sprayDistances.size()) endpoint.sprayDistances.push_back(request.sprayDistances[index]);
                if(index<request.pointSearchOriginalDistances.size())endpoint.pointSearchOriginalDistances.push_back(request.pointSearchOriginalDistances[index]);
                if(index<request.pointTypes.size()) endpoint.pointTypes.push_back(request.pointTypes[index]);
                if(index<request.pointSearchMinDistances.size()) endpoint.pointSearchMinDistances.push_back(request.pointSearchMinDistances[index]);
                if(index<request.pointSearchMaxDistances.size()) endpoint.pointSearchMaxDistances.push_back(request.pointSearchMaxDistances[index]);
            }
            std::vector<nlohmann::json> endpointEvents;
            endpoint.progress=[&](const std::string& event){
                try { const auto e=nlohmann::json::parse(event); if(e.value("type","")=="coverage_seed_batch" || e.value("type","")=="coverage_batch_execution") endpointEvents.push_back(e); } catch(...) {}
                if(request.progress) emitProgress(event);
            };
            const auto nested=evaluate(document,basePath,endpoint);
            nlohmann::json report;
            report["success"]=nested.success;
            report["cancelled"]=nested.cancelled;
            report["collision_endpoint_coverage"]=true;
            report["search_status"]=nested.cancelled?"cancelled":(nested.success?"completed":"failed");
            report["parameters"]={{"point_search_max_angle_deg",request.pointSearchMaxAngleDeg},{"point_search_step_angle_deg",request.pointSearchAngleStepDeg},{"point_search_roll_half_range_deg",request.pointSearchRollHalfRangeDeg},{"point_search_roll_step_deg",request.pointSearchRollStepDeg},{"point_search_step_distance_mm",request.pointSearchDistanceStepMm}};
            report["endpoints"]=nlohmann::json::array();
            std::map<std::size_t,std::pair<std::size_t,std::size_t>> counts;
            for(std::size_t local=0;local<endpointSource.size();++local) {
                const auto original=endpointSource[local];
                std::size_t safe=0,collision=0,checked=0;
                if(local<nested.candidateLayers.size()) {
                    const auto& layer=nested.candidateLayers[local]; checked=layer.candidates.size();
                    for(std::size_t i=0;i<layer.candidates.size();++i) {
                        const auto reason=(local<nested.candidateRejections.size() && i<nested.candidateRejections[local].size())?nested.candidateRejections[local][i]:"unknown";
                        if(reason.empty()) ++safe;
                        else if(reason.find("collision")!=std::string::npos || reason=="state_in_collision" || reason=="clearance_violation") ++collision;
                    }
                }
                counts[original]={safe,collision};
                report["endpoints"].push_back({{"point_index",original},{"original_collision_state","unknown"},{"geometric_candidates_generated",0},{"ik_valid_candidates",checked},{"ik_failed_candidates",0},{"collision_checked_candidates",checked},{"safe_candidates",safe},{"collision_candidates",collision},{"safe_ratio",checked?double(safe)/double(checked):0.0},{"search_status",nested.cancelled?"cancelled":"completed"},{"elapsed_ms",0.0}});
            }
            report["segments"]=nlohmann::json::array();
            std::size_t both=0,one=0,none=0;
            for(const auto& s:request.collisionEndpointSegments) {
                const auto a=counts[s.first].first,b=counts[s.second].first;
                if(a&&b)++both; else if(a||b)++one; else ++none;
                report["segments"].push_back({{"start_point",s.first},{"end_point",s.second},{"start_safe_candidates",a},{"end_safe_candidates",b},{"both_endpoints_have_safe_candidates",a&&b},{"search_status",nested.cancelled?"cancelled":"completed"}});
            }
            report["global"]={{"collision_segments",request.collisionEndpointSegments.size()},{"deduplicated_endpoints",endpointSource.size()},{"completed_endpoints",nested.cancelled?0:endpointSource.size()},{"both_endpoints_have_safe_candidates",both},{"only_one_endpoint_has_safe_candidates",one},{"neither_endpoint_has_safe_candidates",none},{"elapsed_ms",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count()}};
            std::size_t generated=0,ikValid=0,ikFailed=0,checked=0,safeTotal=0,collisionTotal=0;
            for(const auto& e:endpointEvents) {
                if(e.value("type","")=="coverage_seed_batch") generated=e.value("seeds",generated);
                else { ikValid=e.value("ik_representatives",ikValid); ikFailed=e.value("ik_rows_without_root",ikFailed); checked=e.value("collision_queries",checked); safeTotal=e.value("passed_seeds",safeTotal); }
            }
            report["global"]["geometric_candidates_generated"]=generated;
            report["global"]["ik_valid_candidates"]=ikValid;
            report["global"]["ik_failed_candidates"]=ikFailed;
            report["global"]["collision_checked_candidates"]=checked;
            report["global"]["safe_candidates"]=safeTotal;
            report["global"]["collision_candidates"]=collisionTotal;
            if(endpointSource.size()>0 && generated>0) {
                const std::size_t perPoint=generated/endpointSource.size();
                for(auto& row:report["endpoints"]) {
                    row["geometric_candidates_generated"]=perPoint;
                    row["ik_valid_candidates"]=ikValid/endpointSource.size();
                    row["ik_failed_candidates"]=ikFailed/endpointSource.size();
                    row["collision_checked_candidates"]=checked/endpointSource.size();
                    row["safe_candidates"]=safeTotal/endpointSource.size();
                    row["collision_candidates"]=collisionTotal/endpointSource.size();
                    row["safe_ratio"]=row["geometric_candidates_generated"]>0?double(row["safe_candidates"])/double(row["geometric_candidates_generated"]):0.0;
                }
            }
            if(!request.collisionEndpointCheckpoint.empty()) {
                std::ofstream out(request.collisionEndpointCheckpoint);
                if(out) out<<report.dump(2)<<'\n';
            }
            result.nativeIntervalScanJson=report.dump();
            result.success=nested.success; result.cancelled=nested.cancelled; result.diagnostics=nested.diagnostics;
            return result;
        }
        if(!request.pointSearchNextJoints.empty()) {
            if(request.pointSearchNextJoints.size()!=request.plan.cartesianControlPoints.points.size())throw std::invalid_argument("Successor hint count mismatch");
            for(const auto& q:request.pointSearchNextJoints)if(!q.empty() && (q.size()!=6 || !std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);})))throw std::invalid_argument("Invalid successor hint");
        }
        const auto phaseStarted=std::chrono::steady_clock::now();
        PlanningTimingReporter timingReporter(request.progress ? decltype(request.progress)(emitProgress) : decltype(request.progress){});
        auto phaseTime=phaseStarted;
        std::string currentPhase="startup";
        const auto timing=[&](const char* operation,std::size_t calls=0) {
            const auto now=std::chrono::steady_clock::now();
            currentPhase=operation?operation:"unknown";
            timingReporter.setPhase(operation);
            if(request.progress)emitProgress(nlohmann::json{{"type","operation_timing"},{"operation",operation},
                {"seconds",std::chrono::duration<double>(now-phaseTime).count()},{"calls",calls}}.dump());
            phaseTime=now;
        };
        const auto stop = [&]() { return request.cancelled && request.cancelled(); };
        const auto fail = [&](const std::string& code, const std::string& message, bool retry = false) {
            result.diagnostics.push_back({code,message}); result.retryWorkpiecePose = retry;
            result.cancelled = stop(); return result;
        };
        try {
            if(stop()) { return fail("cancelled", "Evaluation cancelled."); }
            if(request.ik.cachedCandidatesOnly && (!request.controlPointsOnly || !request.independentPointsOnly || !request.returnCandidates || request.optimizeAvoidance || request.pointSearchAttempts || request.turnPlanningCompleteInput))
                return fail("invalid_request","GPU cache-only is independent proposal validation; CPU search and path acceptance forbidden.");
            if(request.pointSearchPopulationStrategy<1 || request.pointSearchPopulationStrategy>3)return fail("invalid_request","Invalid point-search population strategy.");
            if(request.pointSearchStartStrategy<0 || request.pointSearchStartStrategy>3)return fail("invalid_request","Invalid point-search start strategy.");
            const int maximumBatchSize=request.collisionGenetic3600?8000:5000;
            if(request.pointSearchBatchSize<4 || request.pointSearchBatchSize>maximumBatchSize || request.pointSearchOuterRound<1 || request.pointSearchSequence<0 || request.pointSearchSequence>100000 || request.pointSearchAttempts<0 || request.pointSearchAttempts>2048 ||
                !std::isfinite(request.pointSearchSeconds) || request.pointSearchSeconds<0 || request.pointSearchSeconds>300 ||
                (request.pointSearchAttempts && !request.independentPointsOnly))
                return fail("invalid_request","Invalid independent point search budget.");
            const double maximumRollHalfRange=request.collisionEndpointCoverageOnly?85.:80.;
            if(!std::isfinite(request.pointSearchRollHalfRangeDeg) || request.pointSearchRollHalfRangeDeg<0 ||
               request.pointSearchRollHalfRangeDeg>maximumRollHalfRange)
                return fail("invalid_request","Point-search roll half range must be within [0, "+
                    std::to_string(int(maximumRollHalfRange))+"] degrees.");
            if(!std::isfinite(request.pointSearchAngleStepDeg) || request.pointSearchAngleStepDeg<=0 || request.pointSearchAngleStepDeg>30 ||
               !std::isfinite(request.pointSearchDistanceStepMm) || request.pointSearchDistanceStepMm<=0 || request.pointSearchDistanceStepMm>1000 ||
               !std::isfinite(request.pointSearchRollStepDeg) || request.pointSearchRollStepDeg<0 || request.pointSearchRollStepDeg>180 ||
               request.pointSearchEvolutionRounds<0 || request.pointSearchEvolutionRounds>64)
                return fail("invalid_request","Invalid deterministic single-point coverage steps.");
            if(!request.pointSearchAttemptLimits.empty() && (request.pointSearchAttemptLimits.size()!=request.plan.cartesianControlPoints.points.size() ||
                std::any_of(request.pointSearchAttemptLimits.begin(),request.pointSearchAttemptLimits.end(),[](int n){return n<0 || n>2048;})))return fail("invalid_request","Invalid per-round per-point search budget.");
            if(!request.pointSearchReferenceDelta.empty() && request.pointSearchReferenceDelta.size()!=request.plan.cartesianControlPoints.points.size())
                return fail("invalid_request","Point search reference count mismatch.");
            for(const auto& q:request.pointSearchReferenceDelta)if(!q.coeffs().allFinite() || std::abs(q.norm()-1)>1e-6)
                return fail("invalid_request","Invalid point search reference.");
            const bool spray=!request.sprayTargets.empty();
            if(request.interiorPathPolicy!="surface_required" && request.interiorPathPolicy!="endpoint_defined_v1")
                return fail("invalid_request","Unknown interior path policy.");
            const bool endpointDefined=request.interiorPathPolicy=="endpoint_defined_v1";
            if(endpointDefined && (request.controlPointsOnly || request.independentPointsOnly || request.pointSearchAttempts))
                return fail("invalid_request","Endpoint-defined paths require a separate dense-only request.");
            if(endpointDefined)result.interiorPathPolicy=request.interiorPathPolicy;
            const auto count=request.plan.cartesianControlPoints.points.size();
            if((!request.pointTypes.empty() && (request.pointTypes.size()!=count || std::any_of(request.pointTypes.begin(),request.pointTypes.end(),[](int t){return t<0 || t>2;}))) ||
                (!request.transitionCenters.empty() && (request.transitionCenters.size()!=count || std::any_of(request.transitionCenters.begin(),request.transitionCenters.end(),[](const auto& p){return !p.allFinite();}))) ||
                !std::isfinite(request.transitionSearchRadius) || request.transitionSearchRadius<0 || request.transitionSearchRadius>10 ||
                !std::isfinite(request.transitionSearchMaxAngleDeg) || request.transitionSearchMaxAngleDeg<=0 || request.transitionSearchMaxAngleDeg>90)
                return fail("invalid_request","Invalid transition semantics or search bounds.");
            const auto isTransition=[&](std::size_t i){return !request.pointTypes.empty() && request.pointTypes[i]==2;};
            if(spray && (request.sprayTargets.size()!=count || request.sprayDistances.size()!=count ||
                !request.sprayAxis.allFinite() || std::abs(request.sprayAxis.norm()-1)>1e-8))
                return fail("invalid_spray","Spray targets, distances and unit tool axis required for every point.");
            if(spray)for(std::size_t i=0;i<count;++i)if(!request.sprayTargets[i].allFinite() ||
                !std::isfinite(request.sprayDistances[i]))
                return fail("invalid_spray","Spray targets and signed distances must be finite.");
            if(!std::isfinite(request.flangeSafetyConeHalfAngleDeg) || request.flangeSafetyConeHalfAngleDeg<=0 || request.flangeSafetyConeHalfAngleDeg>=90 ||
               (!request.flangeSafetyConeAxes.empty() && request.flangeSafetyConeAxes.size()!=count) ||
               std::any_of(request.flangeSafetyConeAxes.begin(),request.flangeSafetyConeAxes.end(),[](const auto& axis){return !axis.allFinite() || axis.norm()<1e-12;}))
                return fail("invalid_request","Invalid flange safety-cone definition.");
            if(!std::isfinite(request.pointSearchMaxAngleDeg) || request.pointSearchMaxAngleDeg<=0 || request.pointSearchMaxAngleDeg>80 ||
                (!spray && request.pointSearchMaxAngleDeg>30))return fail("invalid_request","Invalid point-search angle bound.");
            if(!request.pointSearchInitialSeeds.empty()) {
                if(request.pointSearchInitialSeeds.size()!=count)return fail("invalid_request","Seed pool point count mismatch.");
                for(const auto& pool:request.pointSearchInitialSeeds) {
                    if(pool.size()>5000)return fail("invalid_request","Seed pool exceeds bounded native batch.");
                    for(const auto& seed:pool) {
                        if(seed.size()!=7 || !std::all_of(seed.begin(),seed.end(),[](double v){return std::isfinite(v)&&std::abs(v)<=1+1e-9;}) ||
                            seed[0]*seed[0]+seed[1]*seed[1]+seed[2]*seed[2]>1+1e-9)
                            return fail("invalid_request","Invalid normalized pose seed.");
                    }
                }
            }
            if(!request.pointSearchOriginalDistances.empty() && (request.pointSearchOriginalDistances.size()!=count ||
                std::any_of(request.pointSearchOriginalDistances.begin(),request.pointSearchOriginalDistances.end(),[](double v){return !std::isfinite(v);})))
                return fail("invalid_spray","Invalid immutable source spray distances.");
            const bool collisionOnly=request.sparseCollisionOnly;
            if(!request.pointSearchMaximumClearances.empty() && (request.pointSearchMaximumClearances.size()!=count ||
                std::any_of(request.pointSearchMaximumClearances.begin(),request.pointSearchMaximumClearances.end(),[](double v){return !std::isfinite(v) || v<0;})))
                return fail("invalid_request","Invalid per-point search clearance ceiling.");
            if(collisionOnly && (!request.pointSearchSourceIndices.empty() || !( !request.interiorProbeAnchors.points.empty() || (request.controlPointsOnly && request.independentPointsOnly && request.returnCandidates && !request.optimizeAvoidance && request.verificationTrajectory.points.empty()))))
                return fail("invalid_collision_only_scope","Collision-only is restricted to sparse probes and independent candidates.");
            const bool hardPointContinuity=!request.pointSearchSourceIndices.empty();
            if(hardPointContinuity) {
                if(!request.independentPointsOnly || request.pointSearchSourceIndices.size()!=count || request.pointSearchPreviousJoints.size()!=count)
                    return fail("invalid_request","Hard point continuity requires original source IDs and one predecessor hint per independent point.");
                for(std::size_t i=0;i<count;++i) {
                    const auto& q=request.pointSearchPreviousJoints[i];
                    if((i && request.pointSearchSourceIndices[i]<=request.pointSearchSourceIndices[i-1]) ||
                        (!q.empty() && (q.size()!=6 || !std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);}))))
                        return fail("invalid_request","Invalid hard-continuity predecessor mapping.");
                }
            } else if(!request.pointSearchPreviousJoints.empty())return fail("invalid_request","Predecessors require source IDs.");
            if(hardPointContinuity)result.diagnostics.push_back({"hard_point_continuity_v1","Source-adjacent predecessor required; every actual joint delta obeys the effective per-axis request limit, no modulo; missing predecessor remains pending."});
            const bool distanceSearch=!request.pointSearchMinDistances.empty() || !request.pointSearchMaxDistances.empty();
            if(distanceSearch) {
                if(!spray || request.pointSearchMinDistances.size()!=count || request.pointSearchMaxDistances.size()!=count)
                    return fail("invalid_spray","Distance search bounds require a fixed target and one interval per point.");
                for(std::size_t i=0;i<count;++i)if(!std::isfinite(request.pointSearchMinDistances[i]) || !std::isfinite(request.pointSearchMaxDistances[i]) ||
                    request.pointSearchMinDistances[i]>request.sprayDistances[i]+1e-12 ||
                    request.pointSearchMaxDistances[i]<request.sprayDistances[i]-1e-12)
                    return fail("invalid_spray","Invalid spray distance interval.");
            }
            if(request.independentPointsOnly && (!request.controlPointsOnly || !request.returnCandidates || !request.verificationTrajectory.points.empty() || request.optimizeAvoidance))
                return fail("invalid_request","Independent point batches require candidate reporting and cannot interpolate, optimize or replay paths.");
            if(request.progress) emitProgress("Building isolated planning scene");
            const auto positive = [](double v) { return std::isfinite(v) && v > 0; };
            std::vector<double> jointDeltaLimits(6,std::min(request.maxJointDelta,1.57079632679489661923));
            if(!request.maxJointDeltas.empty()) {
                if(request.maxJointDeltas.size()!=6)return fail("invalid_request","Expected six per-axis joint limits");
                for(std::size_t j=0;j<6;++j) {
                    const double cap=j==5?2.26892802759262845000:1.57079632679489661923;
                    if(!positive(request.maxJointDeltas[j]) || request.maxJointDeltas[j]>cap+1e-14)
                        return fail("invalid_request","Per-axis joint limit exceeds allowed cap");
                    jointDeltaLimits[j]=std::min(request.maxJointDeltas[j],cap);
                }
                result.diagnostics.push_back({"per_axis_joint_delta_v1",nlohmann::json(jointDeltaLimits).dump()});
            }
            if(request.plan.robotId.empty() || request.plan.jointNames.size()!=6 || request.tcpLinkName.empty() ||
                request.plan.cartesianControlPoints.points.empty() || !rigid(request.linkFromTcp) ||
                !positive(request.maxJointDelta) || !positive(request.validationJointStep) || !positive(request.validationTimeStep) ||
                !positive(request.jacobianLengthScale) || !positive(request.minimumSingularValue) ||
                !positive(request.maximumTcpPositionDeviation) || !positive(request.maximumTcpOrientationDeviation) ||
                !std::isfinite(request.minimumClearance) || request.minimumClearance < 0 || request.maxSamplesPerEdge < 2 ||
                request.optimizationIterations<1 || request.optimizationIterations>100 || request.optimizationSeedPaths<1 || request.optimizationSeedPaths>30 ||
                request.ik.seedCount<=0 || request.ik.seedCount>4096 || request.ik.maxIterations<=0 ||
                request.ik.maxCandidatesPerPoint==0 || request.ik.maxCandidatesPerPoint>65536 ||
                !positive(request.ik.positionTolerance) || !positive(request.ik.orientationTolerance) ||
                !positive(request.ik.duplicateTolerance) ||
                (!request.maxJointVelocities.empty() && (request.maxJointVelocities.size()!=6 ||
                    !std::all_of(request.maxJointVelocities.begin(),request.maxJointVelocities.end(),positive))) ||
                (!request.ik.model.seedJoints.empty() && (request.ik.model.seedJoints.size()!=6 ||
                    !std::all_of(request.ik.model.seedJoints.begin(),request.ik.model.seedJoints.end(),[](double q){return std::isfinite(q);})))) {
                return fail("invalid_request", "Robot, ordered joints, TCP and finite positive validation settings are required.");
            }
            if(std::set<std::string>(request.plan.jointNames.begin(),request.plan.jointNames.end()).size() != request.plan.jointNames.size()) {
                return fail("invalid_joints", "Duplicate joint names.");
            }
            const double validationTimeStep=request.validationTimeStep;
            if(!request.controlPointsOnly) result.validationTimeStep=validationTimeStep;
            auto privateDocument = document;
            if(request.workpiece) {
                const auto& object = *request.workpiece;
                auto mesh = std::filesystem::u8path(object.sourcePath);
                if(mesh.is_relative()) { mesh = basePath / mesh; }
                if(object.id.empty() || !object.collisionEnabled || !positive(object.visualScale) ||
                    !positive(object.collisionScale) || !rigid(transform(object.transform)) ||
                    !std::filesystem::is_regular_file(mesh)) {
                    return fail("invalid_workpiece", "Workpiece requires id, valid mesh, pose, positive scales and collision enabled.");
                }
                auto found = std::find_if(privateDocument.objects.begin(),privateDocument.objects.end(),
                    [&](const auto& o) { return o.id == object.id; });
                if(found == privateDocument.objects.end()) { privateDocument.objects.push_back(object); }
                else { *found = object; }
            }
            StoredMotionPlan source = request.plan;
            Eigen::Isometry3d worldFromFrame = Eigen::Isometry3d::Identity();
            if(request.frame == ExternalTrajectoryFrame::Workpiece) {
                const auto found = std::find_if(privateDocument.objects.begin(),privateDocument.objects.end(),
                    [&](const auto& o) { return o.id == request.workpieceId; });
                if(found == privateDocument.objects.end()) { return fail("unknown_workpiece", "Trajectory workpiece frame not found."); }
                worldFromFrame = transform(found->transform);
                if(!rigid(worldFromFrame)) { return fail("invalid_frame", "Non-finite workpiece frame."); }
            }
            double previousTime = -1;
            for(auto& point : source.cartesianControlPoints.points) {
                if(!rigid(point.tcpPose) || !std::isfinite(point.time) || point.time < 0 || point.time <= previousTime) {
                    return fail("invalid_trajectory", "Poses must be rigid; times must be nonnegative and strictly increasing.");
                }
                previousTime = point.time; point.tcpPose = worldFromFrame * point.tcpPose;
            }
            const auto controls=source.cartesianControlPoints.points;
            if(!request.effectiveMotions.empty() && (request.effectiveMotions.size()!=count ||
                std::any_of(request.effectiveMotions.begin(),request.effectiveMotions.end(),[](const auto& m){return m!="J" && m!="L";})))
                return fail("invalid_request","Invalid effective motions");
            const auto destinationAt=[&](double time) {
                auto it=std::lower_bound(controls.begin(),controls.end(),time-1e-10,[](const auto& p,double t){return p.time<t;});
                return std::min(std::size_t(it-controls.begin()),count-1);
            };
            const auto jointAt=[&](double time) {
                const auto index=destinationAt(time);
                if(!request.effectiveMotions.empty()) return request.effectiveMotions[index]=="J";
                return request.continuityPolicy=="geometric_no_flip" && isTransition(index);
            };
            const auto poseAtTime=[&](double time) -> Eigen::Isometry3d {
                const auto i=destinationAt(time);
                if(i==0)return controls.front().tcpPose;
                const auto& a=controls[i-1];const auto& b=controls[i];
                const double t=std::clamp((time-a.time)/(b.time-a.time),0.0,1.0);
                Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
                pose.translation()=(1-t)*a.tcpPose.translation()+t*b.tcpPose.translation();
                pose.linear()=Eigen::Quaterniond(a.tcpPose.linear()).slerp(t,Eigen::Quaterniond(b.tcpPose.linear())).toRotationMatrix();
                return pose;
            };
            const bool interiorProbe=!request.interiorProbeAnchors.points.empty();
            if(interiorProbe && (!endpointDefined || request.controlPointsOnly || request.independentPointsOnly || request.optimizeAvoidance ||
                !request.verificationTrajectory.points.empty() || request.interiorProbeAnchors.points.size()!=count))
                return fail("invalid_request","Invalid sparse interior probe contract.");
            if(interiorProbe && (!std::isfinite(request.interiorTranslationStep) || request.interiorTranslationStep<=0 || request.interiorTranslationStep>.006 ||
                !std::isfinite(request.interiorRotationStep) || request.interiorRotationStep<=0 || request.interiorRotationStep>3.141592653589793/180))
                return fail("invalid_interior_probe_steps","Interior probe requires positive steps at most 6 mm and 1 degree.");
            if(interiorProbe)for(std::size_t i=0;i<count;++i)if(std::abs(request.interiorProbeAnchors.points[i].time-controls[i].time)>1e-10)
                return fail("invalid_request","Interior anchor time mismatch.");
            auto fixed=interiorProbe?request.interiorProbeAnchors.points:request.verificationTrajectory.points;
            if(!fixed.empty()) {
                if(request.optimizeAvoidance) return fail("invalid_validation","Exact replay cannot optimize.");
                const auto originals=source.cartesianControlPoints.points;
                if(std::abs(fixed.front().time-originals.front().time)>1e-8 ||
                   std::abs(fixed.back().time-originals.back().time)>1e-8)
                    return fail("invalid_validation","Exact replay must cover all source times.");
                double last=-1;
                for(const auto& p:fixed) {
                    if(!std::isfinite(p.time) || p.time<=last || p.q.size()!=6 ||
                       !std::all_of(p.q.begin(),p.q.end(),[](double v){return std::isfinite(v);}))
                        return fail("invalid_validation","Invalid replay time or joints.");
                    last=p.time;
                }
                std::set<double> times;
                for(const auto& p:fixed) times.insert(p.time);
                for(const auto& p:originals) times.insert(p.time);
                auto expanded=fixed; expanded.clear(); source.cartesianControlPoints.points.clear();
                for(double time:times) {
                    auto target=originals.front(); target.time=time;
                    auto upper=std::upper_bound(originals.begin(),originals.end(),time,[](double t,const auto& p){return t<p.time;});
                    if(upper==originals.end()) target.tcpPose=originals.back().tcpPose;
                    else if(upper!=originals.begin()) {
                        const auto& a=*(upper-1); const auto& b=*upper;
                        const double t=(time-a.time)/(b.time-a.time);
                        target.tcpPose.translation()=(1-t)*a.tcpPose.translation()+t*b.tcpPose.translation();
                        target.tcpPose.linear()=Eigen::Quaterniond(a.tcpPose.linear()).slerp(t,Eigen::Quaterniond(b.tcpPose.linear())).toRotationMatrix();
                    }
                    source.cartesianControlPoints.points.push_back(target);
                    auto q=fixed.front(); q.time=time;
                    auto next=std::upper_bound(fixed.begin(),fixed.end(),time,[](double t,const auto& p){return t<p.time;});
                    if(next==fixed.end()) q.q=fixed.back().q;
                    else if(next!=fixed.begin()) {
                        const auto& a=*(next-1); const auto& b=*next;
                        const double t=(time-a.time)/(b.time-a.time);
                        for(std::size_t j=0;j<6;++j) q.q[j]=a.q[j]+t*(b.q[j]-a.q[j]);
                    }
                    expanded.push_back(q);
                }
                fixed=std::move(expanded);
            }
            auto sprayTargets=request.sprayTargets;
            for(auto& target:sprayTargets)target=worldFromFrame*target;
            const auto sprayValidAt=[&](const Eigen::Isometry3d& tcp,double time) {
                if(!spray)return true;
                const auto i=destinationAt(time);
                // J/free transitions have no spraying obligation. Boundary endpoints do.
                const bool original=std::abs(time-controls[i].time)<=1e-10;
                // Anchored connection review: process obligations belong to controls.
                // Interior samples validate executable L motion, not a new spray target.
                if(interiorProbe && !original)return true;
                if((original && isTransition(i)) || (!original && jointAt(time)))return true;
                double t=0;std::size_t a=i;
                if(i>0){a=i-1;t=std::clamp((time-controls[a].time)/(controls[i].time-controls[a].time),0.0,1.0);}
                const Eigen::Vector3d target=(1-t)*sprayTargets[a]+t*sprayTargets[i];
                const double distance=(1-t)*request.sprayDistances[a]+t*request.sprayDistances[i];
                return (tcp.translation()+distance*tcp.linear()*request.sprayAxis-target).norm()<=request.maximumTcpPositionDeviation;
            };
            auto transitionCenters=request.transitionCenters;
            if(transitionCenters.empty())for(const auto& p:request.plan.cartesianControlPoints.points)transitionCenters.push_back(p.tcpPose.translation());
            for(auto& center:transitionCenters)center=worldFromFrame*center;
            const bool transitionBox=(request.transitionAxisRanges.array()>=0).all();
            if(!transitionBox && !(request.transitionAxisRanges.array()==-1).all())return fail("transition_bounds","Invalid transition box ranges.");
            if(transitionBox && (!request.transitionAxisRanges.allFinite() || (request.transitionAxisRanges.array()>10).any() || request.transitionReferenceRotations.size()!=count))return fail("transition_bounds","Invalid transition box.");
            for(const auto& q:request.transitionReferenceRotations)if(!q.coeffs().allFinite() || std::abs(q.norm()-1)>1e-6)return fail("transition_bounds","Invalid source rotation.");
            const auto transitionBasis=[&](std::size_t i)->Eigen::Matrix3d {return transitionBox?(worldFromFrame.linear()*request.transitionReferenceRotations[i].toRotationMatrix()).eval():Eigen::Matrix3d::Identity();};
            const auto inTransitionBounds=[&](std::size_t i,const Eigen::Vector3d& position) {
                if(request.transitionPositionUnbounded)return position.allFinite();
                const Eigen::Vector3d delta=position-transitionCenters[i];
                return transitionBox?((transitionBasis(i).transpose()*delta).cwiseAbs().array()<=request.transitionAxisRanges.array()+1e-9).all():delta.norm()<=request.transitionSearchRadius+1e-9;
            };
            for(std::size_t i=0;i<count;++i) {
                if(!isTransition(i))continue;
                if(!inTransitionBounds(i,controls[i].tcpPose.translation()))
                    return fail("transition_bounds","Transition TCP exceeds source-anchored workspace.");
                if(request.transitionReferenceRotations.size()==count) {
                    const Eigen::Quaterniond reference(worldFromFrame.linear()*request.transitionReferenceRotations[i].toRotationMatrix());
                    const Eigen::Quaterniond actual(controls[i].tcpPose.linear());
                    if(reference.angularDistance(actual)>request.transitionSearchMaxAngleDeg*3.14159265358979323846/180+1e-10)
                        return fail("transition_bounds","Transition orientation exceeds source-anchored 90-degree maximum.");
                }
            }
            if(spray) {
                if(!endpointDefined && source.cartesianControlPoints.points.size()!=sprayTargets.size())
                    return fail("spray_surface_path_required","Expanded replay requires an explicit surface target path.");
                for(std::size_t i=0;i<sprayTargets.size();++i) {
                    const auto& tcp=controls[i].tcpPose;
                    if(!isTransition(i)) {
                        const Eigen::Vector3d predicted=tcp.translation()+request.sprayDistances[i]*tcp.linear()*request.sprayAxis;
                        const double error=(predicted-sprayTargets[i]).norm();
                        if(error>request.maximumTcpPositionDeviation) {
                            return fail("spray_target_error",nlohmann::json{
                                {"point_index",i},{"tcp_m",{tcp.translation().x(),tcp.translation().y(),tcp.translation().z()}},
                                {"target_m",{sprayTargets[i].x(),sprayTargets[i].y(),sprayTargets[i].z()}},
                                {"spray_axis_tool",{request.sprayAxis.x(),request.sprayAxis.y(),request.sprayAxis.z()}},
                                {"spray_axis_world",{(tcp.linear()*request.sprayAxis).x(),(tcp.linear()*request.sprayAxis).y(),(tcp.linear()*request.sprayAxis).z()}},
                                {"spray_distance_m",request.sprayDistances[i]},
                                {"predicted_target_m",{predicted.x(),predicted.y(),predicted.z()}},
                                {"error_m",error},{"tolerance_m",request.maximumTcpPositionDeviation}}
                            .dump());
                        }
                    }
                }
                if(!request.controlPointsOnly && !endpointDefined)
                    return fail("spray_surface_path_required","Interpolation requires an explicit surface target path; no straight surface assumption is made.");
                if(endpointDefined)for(const auto& p:source.cartesianControlPoints.points)
                    if(!sprayValidAt(p.tcpPose,p.time))return fail("endpoint_definition_incompatible","Endpoint-defined TCP, orientation, target and distance are incompatible.");
            }
            ProjectPlanningRequest sceneRequest;
            sceneRequest.robotId = source.robotId; sceneRequest.jointNames = source.jointNames;
            sceneRequest.collisionDetectorIds = request.collisionDetectorIds;
            sceneRequest.collisionPairKeys = request.collisionPairKeys;
            sceneRequest.minimumClearanceEnabled=request.minimumClearanceEnabled || request.minimumClearance>0;
            sceneRequest.minimumClearance=request.minimumClearance;
            sceneRequest.measureClearanceFailures=request.retainClearanceFallback;
            sceneRequest.ignoreJointLimits=request.ignoreJointLimits;
            std::string error;
            if(request.workpiece) {
                auto selected=privateDocument;
                auto& detectors=selected.collision.detectors;
                detectors.erase(std::remove_if(detectors.begin(),detectors.end(),[&](const auto& d) {
                    return std::find(request.collisionDetectorIds.begin(),request.collisionDetectorIds.end(),d.id)==request.collisionDetectorIds.end();
                }),detectors.end());
                const auto buildPlan=simulation_runtime::ProjectCollisionDetectorBuilder::collectBuildPlan(selected);
                if(!buildPlan.requiresSceneObject(request.workpiece->id,request.workpiece->name,request.workpiece->objectType)) {
                    return fail("workpiece_not_in_detectors","Imported workpiece is absent from selected collision detectors.");
                }
            }
            // A native capability binds assets and GUI scene identity. JSON cannot
            // supply it. Keep exactly one geometry pool; never cache pass results.
            // Strict physical validation and immutable geometry lifetime are independent.
            std::unique_lock<std::mutex> sceneLease;
            std::shared_ptr<ReusablePlanningResources> resources;
            // Independent single-point coverage reuses the immutable scene
            // across optimization rounds as well. The previous scope only
            // allowed cache-only/interior-probe requests, causing every
            // collision round to rebuild the same private scene pool.
            const bool poolAllowed=request.candidateCache && !request.geometryPoolContext.empty() &&
                !request.workpiece && (request.ik.cachedCandidatesOnly || interiorProbe ||
                (request.singlePointCoverage && request.independentPointsOnly));
            bool reusedScene=false;
            if(poolAllowed) {
                sceneLease=std::unique_lock<std::mutex>(request.candidateCache->sceneMutex);
                const auto key=nlohmann::json{{"scene",request.geometryPoolContext},{"base",basePath.generic_u8string()},
                    {"robot",source.robotId},{"joints",source.jointNames},{"detectors",request.collisionDetectorIds},
                    {"ignore_joint_limits",sceneRequest.ignoreJointLimits},{"collision_pair_keys",sceneRequest.collisionPairKeys},
                    {"measure_clearance_failures",sceneRequest.measureClearanceFailures},{"clearance_enabled",sceneRequest.minimumClearanceEnabled},{"clearance",sceneRequest.minimumClearance}}.dump();
                if(request.candidateCache->sceneContext==key && request.candidateCache->sceneResources) {
                    resources=std::static_pointer_cast<ReusablePlanningResources>(request.candidateCache->sceneResources);
                    reusedScene=true;
                } else {
                    request.candidateCache->sceneResources.reset();request.candidateCache->sceneContext=key;
                    resources=std::make_shared<ReusablePlanningResources>();
                    request.candidateCache->sceneResources=resources;
                }
            } else resources=std::make_shared<ReusablePlanningResources>();
            struct ReleasePool {
                std::shared_ptr<ReusablePlanningResources> resources;
                std::shared_ptr<CandidateValidationCache> owner;
                const ExternalTrajectoryEvaluationResult& result;
                const ExternalTrajectoryEvaluationRequest& request;
                int exceptions=std::uncaught_exceptions();
                ~ReleasePool(){
                    if(resources->queries)resources->queries->endEvaluation();
                    if(owner && (std::uncaught_exceptions()>exceptions || result.cancelled || (request.cancelled && request.cancelled()) || std::any_of(result.diagnostics.begin(),result.diagnostics.end(),[](const auto& d){return d.code=="evaluation_failed" || d.code.rfind("invalid_",0)==0;}))){owner->sceneResources.reset();owner->sceneContext.clear();}
                }
            } releasePool{resources,poolAllowed?request.candidateCache:nullptr,result,request};
            if(!resources->scene)resources->scene=ProjectPlanningSceneBuilder::build(privateDocument,basePath,sceneRequest,&error);
            auto* scene=resources->scene.get();
            if(!scene) { return fail("invalid_scene",error); }
            if(request.progress)emitProgress(nlohmann::json{{"type","planning_scene_pool"},{"reused",reusedScene},
                {"validation_results_reused",false},{"capacity",1}}.dump());
            const auto baffleStatus=nlohmann::json::parse(scene->virtualBaffleStatus());
            for(const auto& b:baffleStatus["objects"])if(!b.value("enabled",false))
                result.diagnostics.push_back({"virtual_baffle_disabled",b.value("object_id",std::string())+": "+b.value("diagnostic",std::string())});
            // Fail closed when selected filters did not materialize any collision pairs.
            nlohmann::json effectivePairKeys=nlohmann::json::object();
            for(const auto& id : request.collisionDetectorIds) {
                bool effective = false;
                std::set<std::string> actual;
                for(const auto& diagnostic : scene->collisionRuntime().pairDiagnostics(id)) {
                    if(diagnostic.effective) {
                        effective = true;
                        actual.insert(collisionPairKey(diagnostic));
                    }
                }
                if(!effective) { return fail("empty_collision_pairs", "No effective collision pairs for detector: " + id); }
                const auto selection=request.collisionPairKeys.find(id);
                if(selection!=request.collisionPairKeys.end() &&
                    actual!=std::set<std::string>(selection->second.begin(),selection->second.end()))
                    return fail("collision_pair_mismatch","Effective collision pairs differ from selection: " + id);
                effectivePairKeys[id]=actual;
            }
            if(request.progress)emitProgress(nlohmann::json{{"type","effective_collision_pairs"},
                {"pairs",effectivePairKeys}}.dump());
            auto* runtime=scene->simulationRuntime().robot(source.robotId);
            if(!runtime || runtime->model.linkNameToIndex.count(request.tcpLinkName)==0) {
                return fail("unknown_tcp_link","TCP link is absent from the actual robot model.");
            }
            // Sum of model translations bounds the displacement between any two
            // reachable configurations. This is a sampling envelope, not a new
            // user position restriction; final states still require native IK.
            double transitionReach=2*request.linkFromTcp.translation().norm();
            for(const auto& joint:runtime->model.joints)
                transitionReach+=2*(joint.T_parent_joint.translation().norm()+joint.T_joint_child.translation().norm());
            transitionReach=std::max(transitionReach,1e-3);
            std::vector<std::size_t> dofs;
            for(const auto& name : source.jointNames) {
                const auto& joint=runtime->model.joints.at(runtime->model.jointNameToIndex.at(name));
                if(joint.type!=robot::JointType::Revolute) { return fail("unsupported_joint","Multi-IK currently requires six revolute joints."); }
                dofs.push_back(static_cast<std::size_t>(joint.dofIndex));
            }
            const auto experimentFlag=[](const wchar_t* name){wchar_t value[8]={};return GetEnvironmentVariableW(name,value,8)==0 || value[0]!=L'0';};
            const bool stateCacheEnabled=experimentFlag(L"RWS_EXPERIMENT_STATE_CACHE");
            const bool readyBatchEnabled=experimentFlag(L"RWS_EXPERIMENT_READY_BATCH");
            detail::CudaSeedSolver::Profile gpuProfile;detail::CudaSeedSolver::ProfileScope gpuScope(gpuProfile);
            std::size_t fkHits=0,fkMisses=0,singularityHits=0,singularityMisses=0;
            std::size_t nativeIkCacheHits=0,nativeIkCacheMisses=0,nativeIkCacheRoots=0;
            double retrySeconds=0;std::size_t retryAttempts=0;
            std::map<std::string,Eigen::Isometry3d> fkCache;
            std::map<std::string,bool> singularityCache;
            const auto stateKey=[](const std::vector<double>& q){return std::string(reinterpret_cast<const char*>(q.data()),q.size()*sizeof(double));};
            struct ReportProfile {std::function<void()> report;~ReportProfile(){try{report();}catch(...){}}} reportProfile{[&](){
                if(request.progress)emitProgress(nlohmann::json{{"type","acceleration_profile"},
                    {"gpu_calls",gpuProfile.calls},{"gpu_seeds",gpuProfile.seeds},{"gpu_max_batch",gpuProfile.maxBatch},
                    {"constant_uploads",gpuProfile.constantUploads},{"gpu_queue_s",gpuProfile.queue},
                    {"upload_workspace_pack_s",gpuProfile.upload},{"launch_sync_s",gpuProfile.compute},{"download_s",gpuProfile.download},{"kernel_event_s",gpuProfile.kernelEvent},{"kernel_event_samples",gpuProfile.eventSamples},
                    {"fk_hits",fkHits},{"fk_misses",fkMisses},{"singularity_hits",singularityHits},{"singularity_misses",singularityMisses},
                    {"native_ik_cache_hits",nativeIkCacheHits},{"native_ik_cache_misses",nativeIkCacheMisses},{"native_ik_cache_roots",nativeIkCacheRoots},
                    {"retry_attempts",retryAttempts},{"summed_retry_elapsed_including_wait_s",retrySeconds}}.dump());
            }};
            const auto fk = [&](const std::vector<double>& q) -> Eigen::Isometry3d {
                // Numerical IK probes are kinematic only and can temporarily exceed limits.
                // Final candidates and every validation sample are checked separately.
                for(std::size_t j=0;j<dofs.size();++j) { runtime->instance->setJoint(dofs[j],q.at(j)); }
                ModelJointCoupling::update(*runtime->instance);
                const bool cacheable=stateCacheEnabled && q.size()==6 && std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);});
                const auto key=cacheable?stateKey(q):std::string();
                if(cacheable){const auto hit=fkCache.find(key);if(hit!=fkCache.end()){++fkHits;return hit->second;}}
                ++fkMisses;
                Eigen::Isometry3d pose = scene->linkWorldTransform(request.tcpLinkName) * request.linkFromTcp;
                if(!rigid(pose)) { throw std::runtime_error("Invalid TCP transform."); }
                if(cacheable){if(fkCache.size()>=32768)fkCache.clear();fkCache.emplace(key,pose);}
                return pose;
            };
            // Capture the actual model TCP pose for every trajectory sample on
            // every exit path, including cancellation and partial interior
            // probes.  The JSON bridge serializes these snapshots in the
            // caller's declared frame; q-only samples remain legacy data.
            struct NativeFkSnapshot {
                ExternalTrajectoryEvaluationResult& result;
                std::function<Eigen::Isometry3d(const std::vector<double>&)> fk;
                ~NativeFkSnapshot() noexcept {
                    try {
                        result.jointPointTcpPoses.clear();
                        result.jointPointTcpPoses.reserve(result.plan.trajectory.points.size());
                        for(const auto& point:result.plan.trajectory.points) {
                            const auto pose=fk(point.q);
                            if(!pose.matrix().allFinite()) { result.jointPointTcpPoses.clear(); return; }
                            result.jointPointTcpPoses.push_back(pose);
                        }
                    } catch(...) { result.jointPointTcpPoses.clear(); }
                }
            } nativeFkSnapshot{result, std::function<Eigen::Isometry3d(const std::vector<double>&)>(fk)};
            auto ikOptions = request.ik;
            ikOptions.model.robotId = source.robotId; ikOptions.model.jointNames = source.jointNames;
            ikOptions.model.worldForwardKinematics = fk;
            const ModelTcpJacobian tcpJacobian(*runtime->instance,source.jointNames,request.tcpLinkName);
            ikOptions.model.worldGeometricJacobian=[&](const auto& q,const auto& tcp,auto& jacobian) {
                return tcpJacobian.evaluate(q,tcp,jacobian);
            };
            ikOptions.cancelled = stop;
            ikOptions.planWholeTrajectoryTurns=request.controlPointsOnly && request.turnPlanningCompleteInput;
            ikOptions.turnPlanningProgress=[&](std::size_t done,std::size_t total) {
                if(request.progress)emitProgress(nlohmann::json{{"type","turn_planning_progress"},{"done",done},{"total",total}}.dump());
            };
            // Actual model bounds, never nominal ABB limits. Continuous axes require an explicit window.
            const auto dimension = source.jointNames.size();
            if(ikOptions.lower.empty() && ikOptions.upper.empty()) {
                for(const auto& bound : scene->jointBounds()) {
                    if(bound.continuous && !request.ignoreJointLimits) { return fail("search_window_required", "Continuous joints require explicit finite IK search bounds."); }
                    ikOptions.lower.push_back(request.ignoreJointLimits?-6.28318530717958647692:bound.lower);
                    ikOptions.upper.push_back(request.ignoreJointLimits?6.28318530717958647692:bound.upper);
                }
            }
            if(ikOptions.lower.size()!=dimension || ikOptions.upper.size()!=dimension) {
                return fail("invalid_bounds","IK search bounds must match joint count.");
            }
            for(std::size_t j=0;j<dimension;++j) {
                const auto& bound=scene->jointBounds()[j];
                if(!bound.continuous && !request.ignoreJointLimits) {
                    ikOptions.lower[j]=std::max(ikOptions.lower[j],bound.lower);
                    ikOptions.upper[j]=std::min(ikOptions.upper[j],bound.upper);
                }
                if(!std::isfinite(ikOptions.lower[j]) || !std::isfinite(ikOptions.upper[j]) || ikOptions.lower[j]>=ikOptions.upper[j] ||
                    std::abs(ikOptions.lower[j])>1e6 || std::abs(ikOptions.upper[j])>1e6) {
                    return fail("invalid_bounds","Invalid or empty IK search window.");
                }
            }

            if(request.ignoreJointLimits) {
                nlohmann::json physical=nlohmann::json::array();
                for(std::size_t j=0;j<dimension;++j)physical.push_back({{"joint",source.jointNames[j]},
                    {"lower_rad",scene->jointBounds()[j].lower},{"upper_rad",scene->jointBounds()[j].upper}});
                result.diagnostics.push_back({"joint_limits_ignored_collision_screening_v1",
                    nlohmann::json{{"physical_limits",physical},{"search_lower_rad",ikOptions.lower},
                        {"search_upper_rad",ikOptions.upper},{"policy","record_only; one_click_optimization_enforces_limits"}}.dump()});
            }

            // Compact transport keeps the IK proposal cache inside native.
            // Python requests carry only the scene/trajectory controls; roots
            // and warm starts are restored by pose/model identity here.
            const bool nativeIkCacheEnabled = request.compactTransport && request.candidateCache &&
                !request.candidateCacheContext.empty() && request.controlPointsOnly && fixed.empty();
            bool nativeIkCacheComplete=nativeIkCacheEnabled;
            auto nativeIkKey = [&](std::size_t index) {
                const auto& p=source.cartesianControlPoints.points.at(index);
                std::vector<double> matrix(p.tcpPose.matrix().data(),p.tcpPose.matrix().data()+16);
                return nlohmann::json{{"context",request.candidateCacheContext},{"robot",source.robotId},
                    {"joints",source.jointNames},{"tcp_link",request.tcpLinkName},{"link_from_tcp",std::vector<double>(request.linkFromTcp.matrix().data(),request.linkFromTcp.matrix().data()+16)},
                    {"pose",matrix},{"lower",ikOptions.lower},{"upper",ikOptions.upper},
                    {"position_tolerance",ikOptions.positionTolerance},{"orientation_tolerance",ikOptions.orientationTolerance}}.dump();
            };
            if(nativeIkCacheEnabled) {
                std::lock_guard<std::mutex> lock(request.candidateCache->mutex);
                if(request.candidateCache->context!=request.candidateCacheContext) {
                    request.candidateCache->passed.clear();
                    request.candidateCache->ik.clear();
                    request.candidateCache->context=request.candidateCacheContext;
                }
                if(ikOptions.cachedCandidates.size()<count)ikOptions.cachedCandidates.resize(count);
                if(ikOptions.preferredJoints.size()<count)ikOptions.preferredJoints.resize(count);
                if(ikOptions.neighbourSeeds.size()<count)ikOptions.neighbourSeeds.resize(count);
                for(std::size_t i=0;i<count;++i) {
                    const auto it=request.candidateCache->ik.find(nativeIkKey(i));
                    if(it==request.candidateCache->ik.end()){nativeIkCacheComplete=false;++nativeIkCacheMisses;continue;}
                    ++nativeIkCacheHits; nativeIkCacheRoots+=it->second.roots.size();
                    if(ikOptions.cachedCandidates[i].empty())ikOptions.cachedCandidates[i]=it->second.roots;
                    if(ikOptions.preferredJoints[i].empty())ikOptions.preferredJoints[i]=it->second.preferred;
                    if(ikOptions.neighbourSeeds[i].empty())ikOptions.neighbourSeeds[i]=it->second.neighbours;
                }
            }

            // Validate once against the original scene. Failure or an unsupported
            // mechanism retains the original FK/Jacobian and serial search.
            std::vector<std::shared_ptr<ModelChainKinematics>> fastChains;
            try {
                auto chain=std::make_shared<ModelChainKinematics>(*runtime->instance,source.jointNames,request.tcpLinkName,request.linkFromTcp);
                auto check=ikOptions.model.seedJoints;
                if(check.size()!=6){check.clear();for(auto dof:dofs)check.push_back(runtime->instance->getState().q.at(dof));}
                for(int sample=0;sample<25;++sample) {
                    auto q=check;
                    for(int c=0;c<6;++c)q[c]=std::clamp(q[c]+(sample?0.2*std::sin(sample*1.37+c*2.23):0.0),ikOptions.lower[c],ikOptions.upper[c]);
                    const auto actual=fk(q),accelerated=chain->forward(q);
                    ModelChainKinematics::Matrix originalJacobian,chainJacobian;
                    if(!actual.matrix().isApprox(accelerated.matrix(),1e-10) ||
                        !tcpJacobian.evaluate(q,actual,originalJacobian) ||
                        !chain->jacobian(q,accelerated,chainJacobian) ||
                        !originalJacobian.isApprox(chainJacobian,1e-10))
                        throw std::runtime_error("Actual-model FK/Jacobian cross-check failed");
                }
                for(int lane=0;lane<6;++lane)fastChains.push_back(std::make_shared<ModelChainKinematics>(*chain));
                result.diagnostics.push_back({"model_chain_ik_v1","Validated actual-model TCP chain; six private IK lanes; original scene FK, collision, limits and singularity gates retained."});
            } catch(const std::exception& error) {
                fastChains.clear();
                result.diagnostics.push_back({"model_chain_ik_fallback",std::string("Original solver retained: ")+error.what()});
            }
            const bool parallelPointIk=fastChains.size()==6 && !ikOptions.classifyConfiguration;
            if(parallelPointIk) {
                for(const auto& chain:fastChains) {
                    auto lane=ikOptions.model;
                    lane.worldForwardKinematics=[chain](const auto& q){return chain->forward(q);};
                    lane.worldGeometricJacobian=[chain](const auto& q,const auto& tcp,auto& jac){return chain->jacobian(q,tcp,jac);};
                    ikOptions.parallelModels.push_back(std::move(lane));
                }
                result.diagnostics.push_back({"all_stage_seed_parallel_ik_v1",
                    "Six private numerical seed lanes for ordered original/continuity/endpoint IK; predecessor, turn planning and acceptance remain ordered; cached roots need no solve."});
            }

            std::string stateFailure;
            std::unique_ptr<detail::ReadyIkBatch> readyBatch;
            const auto device=fastChains.front()->deviceDescription();
            if(request.nativeGpuIk) {
                if(fastChains.size()!=6)throw std::runtime_error("GPU requires validated actual model chain");
                const auto lower=ikOptions.lower,upper=ikOptions.upper;
                const double pos=ikOptions.positionTolerance,rot=ikOptions.orientationTolerance;
                ikOptions.deviceSeedSolver=[device,lower,upper,pos,rot,stop](const auto& goals,const auto& seeds,int iterations) {
                    return detail::CudaSeedSolver::solveMany(device,goals,seeds,lower,upper,iterations,stop,pos,rot);
                };
                if(readyBatchEnabled){
                    readyBatch=std::make_unique<detail::ReadyIkBatch>(ikOptions.deviceSeedSolver,stateFailure);
                    ikOptions.deviceSeedSolver=[&](const auto& goals,const auto& seeds,int iterations){return readyBatch->solve(goals,seeds,iterations);};
                }
                result.diagnostics.push_back({"native_cuda_all_ik_v3","GPU numerical IK for initial, tracking, search and endpoint seeds; native FK, turns and physical acceptance retained; no CPU numerical fallback."});
            }
            // IK-Geo is the direct all-root solver for the verified M-710
            // spherical-wrist/parallel-axis geometry. Build its geometric model
            // from the same device chain used by native FK, including coupling,
            // base and tool transforms.
            struct DirectIkGeoModel {
                bool valid=false;
                ik_geo::Kinematics kin;
                Eigen::Matrix<double,6,6> W=Eigen::Matrix<double,6,6>::Identity();
                Eigen::Matrix<double,6,1> offset=Eigen::Matrix<double,6,1>::Zero();
                Eigen::Matrix<double,6,6> inverse=Eigen::Matrix<double,6,6>::Identity();
                Eigen::Isometry3d home=Eigen::Isometry3d::Identity();
                Eigen::Vector3d origin=Eigen::Vector3d::Zero();
            } directGeo;
            const auto geoMatrix=[](const std::vector<double>& v,std::size_t n){
                Eigen::Matrix4d m; for(int i=0;i<4;++i)for(int j=0;j<4;++j)m(i,j)=v[n*16+i*4+j]; return Eigen::Isometry3d(m);
            };
            try {
                auto& g=directGeo; g.home=geoMatrix(device.base,0); std::vector<Eigen::Vector3d> origins; int c=0;
                for(std::size_t k=0;k<device.movable.size();++k) {
                    g.home=g.home*geoMatrix(device.fixed,k);
                    if(device.movable[k]) {
                        origins.push_back(g.home.translation());
                        g.kin.H.col(c)=g.home.linear()*Eigen::Vector3d(device.axes[k*3],device.axes[k*3+1],device.axes[k*3+2]);
                        for(int j=0;j<6;++j)g.W(c,j)=device.weights[k*6+j];
                        g.offset[c]=device.offsets[k]; ++c;
                    }
                }
                g.home=g.home*geoMatrix(device.tool,0);
                if(c!=6 || std::abs(g.W.determinant())<1e-10 || origins.size()!=6)throw std::runtime_error("IK-Geo coupling/model unsupported");
                if(g.kin.H.col(1).cross(g.kin.H.col(2)).norm()>1e-9 ||
                   std::max((origins[4]-origins[3]).cross(g.kin.H.col(3)).norm(),(origins[4]-origins[5]).cross(g.kin.H.col(5)).norm())>1e-9)
                    throw std::runtime_error("IK-Geo geometry is not parallel-axis spherical-wrist");
                if(g.kin.H.col(1).dot(g.kin.H.col(2))<0){g.kin.H.col(2)*=-1;g.W.row(2)*=-1;g.offset[2]*=-1;}
                g.inverse=g.W.inverse().eval(); g.origin=origins[0]; origins[3]=origins[4]; origins[5]=origins[4];
                g.kin.P.col(0).setZero(); for(int j=1;j<6;++j)g.kin.P.col(j)=origins[j]-origins[j-1]; g.kin.P.col(6)=g.home.translation()-origins[5];
                g.valid=true;
            } catch(...) { directGeo.valid=false; }
            const auto directIkGeoRoots=[&](const std::vector<robottrajectory::TimedCartesianPoint>& points) {
                std::vector<std::vector<std::vector<double>>> rows(points.size()); if(!directGeo.valid)return rows;
                const double pi=3.14159265358979323846;
                for(std::size_t i=0;i<points.size();++i) {
                    const auto& tcp=points[i].tcpPose; const auto raw=ik_geo::sphericalTwoParallel(
                        tcp.linear()*directGeo.home.linear().transpose(), tcp.translation()-directGeo.origin, directGeo.kin);
                    const auto preferred=ikOptions.model.seedJoints.size()==6?ikOptions.model.seedJoints:std::vector<double>(6,0.0);
                    for(const auto& r:raw.joints) {
                        if(r.size()!=6)continue; Eigen::Matrix<double,6,1> t;
                        for(int j=0;j<6;++j){double p=directGeo.offset[j];for(int k=0;k<6;++k)p+=directGeo.W(j,k)*preferred[k];t[j]=r[j]+2*pi*std::round((p-r[j])/(2*pi));}
                        const auto q=(directGeo.inverse*(t-directGeo.offset)).eval(); std::vector<double> v(q.data(),q.data()+6); bool inside=true;
                        for(int j=0;j<6;++j)inside &= std::isfinite(v[j]) && v[j]>=ikOptions.lower[j] && v[j]<=ikOptions.upper[j];
                        if(!inside)continue; const auto fk=ikOptions.model.worldForwardKinematics(v);
                        if(!fk.matrix().allFinite() || (fk.translation()-tcp.translation()).norm()>ikOptions.positionTolerance || Eigen::Quaterniond(fk.linear()).angularDistance(Eigen::Quaterniond(tcp.linear()))>ikOptions.orientationTolerance)continue;
                        if(!std::any_of(rows[i].begin(),rows[i].end(),[&](const auto& x){double d=0;for(int j=0;j<6;++j)d=std::max(d,std::abs(x[j]-v[j]));return d<ikOptions.duplicateTolerance;}))rows[i].push_back(std::move(v));
                    }
                }
                return rows;
            };
            if(request.diagnoseIkBranches) {
                using Json=nlohmann::json;
                if(source.cartesianControlPoints.points.size()>64)
                    throw std::runtime_error("IK branch audit accepts at most 64 diagnostic poses");
                Json audit={{"model_valid",directGeo.valid},{"scope","diagnostic_only; no accepted roots supplied"},
                    {"lower_rad",ikOptions.lower},{"upper_rad",ikOptions.upper},{"points",Json::array()}};
                if(directGeo.valid)for(std::size_t i=0;i<source.cartesianControlPoints.points.size();++i) {
                    const auto& tcp=source.cartesianControlPoints.points[i].tcpPose;
                    const auto raw=ik_geo::sphericalTwoParallel(tcp.linear()*directGeo.home.linear().transpose(),
                        tcp.translation()-directGeo.origin,directGeo.kin);
                    Json point={{"point_index",i},{"branches",Json::array()}};
                    for(std::size_t branch=0;branch<raw.joints.size();++branch) {
                        const auto& root=raw.joints[branch];if(root.size()!=6)continue;
                        // Exhaust all physical turns intersecting finite controller
                        // bounds. Coupling is applied before testing the bounds.
                        Eigen::Matrix<double,6,1> physicalLo=directGeo.offset,physicalHi=directGeo.offset;
                        for(int j=0;j<6;++j)for(int k=0;k<6;++k) {
                            physicalLo[j]+=directGeo.W(j,k)*(directGeo.W(j,k)>=0?ikOptions.lower[k]:ikOptions.upper[k]);
                            physicalHi[j]+=directGeo.W(j,k)*(directGeo.W(j,k)>=0?ikOptions.upper[k]:ikOptions.lower[k]);
                        }
                        std::array<int,6> lo{},hi{},turn{};
                        constexpr double tau=6.28318530717958647692;
                        for(int j=0;j<6;++j) {
                            // Include adjacent out-of-limit representatives so an
                            // infeasible branch still reports its limiting joints.
                            lo[j]=int(std::floor((physicalLo[j]-root[j])/tau));
                            hi[j]=int(std::ceil((physicalHi[j]-root[j])/tau));turn[j]=lo[j];
                        }
                        double bestViolation=std::numeric_limits<double>::infinity();
                        std::vector<double> bestQ;std::size_t feasible=0;bool done=false;
                        while(!done) {
                            Eigen::Matrix<double,6,1> t;
                            for(int j=0;j<6;++j)t[j]=root[j]+tau*turn[j];
                            const auto q=(directGeo.inverse*(t-directGeo.offset)).eval();
                            double violation=0.;for(int j=0;j<6;++j)
                                violation+=std::max({0.,ikOptions.lower[j]-q[j],q[j]-ikOptions.upper[j]});
                            if(violation<bestViolation){bestViolation=violation;bestQ.assign(q.data(),q.data()+6);}
                            if(violation<1e-10)++feasible;
                            for(int j=5;j>=0;--j){if(turn[j]<hi[j]){++turn[j];break;}turn[j]=lo[j];if(j==0)done=true;}
                        }
                        const auto actual=ikOptions.model.worldForwardKinematics(bestQ);
                        Json violations=Json::array();for(int j=0;j<6;++j)
                            if(bestQ[j]<ikOptions.lower[j]-1e-10 || bestQ[j]>ikOptions.upper[j]+1e-10)
                                violations.push_back({{"joint",source.jointNames[j]},{"q_rad",bestQ[j]},
                                    {"lower_rad",ikOptions.lower[j]},{"upper_rad",ikOptions.upper[j]}});
                        point["branches"].push_back({{"branch",branch},{"least_squares",branch<raw.least_squares.size()?raw.least_squares[branch]:false},
                            {"in_limit_turn_representatives",feasible},{"nearest_limit_q_rad",bestQ},{"violations",violations},
                            {"position_error_m",(actual.translation()-tcp.translation()).norm()},
                            {"orientation_error_rad",Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(tcp.linear()))}});
                    }
                    audit["points"].push_back(std::move(point));
                }
                result.diagnostics.push_back({"ik_analytic_branch_audit_v1",audit.dump()});
            }
            const std::size_t gpuSeedCapacity=request.nativeGpuIk?detail::CudaSeedSolver::batchSeedCapacity():0;
            const auto gpuPoseRoots=[&](const auto& points,const std::vector<double>& warm,int iterations,int seedCount) {
                if(!ikOptions.deviceSeedSolver)
                    throw std::runtime_error("gpuPoseRoots requires an initialized CUDA deviceSeedSolver");
                std::vector<std::vector<std::vector<double>>> rows(points.size());
                std::vector<Eigen::Matrix4d> goals;std::vector<std::vector<double>> seeds;std::vector<std::size_t> owners;
                const int primes[]={2,3,5,7,11,13};
                const auto flush=[&]() {
                    auto roots=ikOptions.deviceSeedSolver(goals,seeds,iterations);
                    for(std::size_t k=0;k<roots.size();++k)if(roots[k].size()==6) {
                        auto& dest=rows[owners[k]];const auto& q=roots[k];
                        // Only exact unwrapped duplicates are removed. Different
                        // legal turns and coupled-model branches remain distinct.
                        if(!std::any_of(dest.begin(),dest.end(),[&](const auto& v){double d=0;for(int j=0;j<6;++j)d=std::max(d,std::abs(v[j]-q[j]));return d<ikOptions.duplicateTolerance;}))dest.push_back(q);
                    }
                    goals.clear();seeds.clear();owners.clear();
                };
                // Dense interval verification probes multiple deterministic
                // seeds per pose in the same CUDA submission. This separates
                // single-seed convergence misses from genuinely difficult
                // TCP poses without introducing transport batches.
                // Geometric coverage accepts one representative root per pose. Its
                // zero-extra-seed call uses only the warm seed; dense verification
                // and explicit branch/retry searches retain their seed budgets.
                const int seedLimit=request.singlePointCoverage && seedCount==0 ? 1 :
                    request.sparseCollisionOnly ? std::max(2,seedCount+1) : seedCount+1;
                for(std::size_t i=0;i<points.size();++i)for(int n=0;n<seedLimit;++n) {
                    if(stop())throw std::runtime_error("GPU IK cancelled");
                    auto q=warm;
                    if(i<ikOptions.neighbourSeeds.size() && !ikOptions.neighbourSeeds[i].empty() && ikOptions.neighbourSeeds[i].front().size()==6)
                        q=ikOptions.neighbourSeeds[i].front();
                    if(n || q.size()!=6){
                        q.resize(6);
                        for(int j=0;j<6;++j){
                            int k=n+1+ikOptions.seedOffset;
                            double r=0,f=1./primes[j];
                            while(k){r+=f*(k%primes[j]);k/=primes[j];f/=primes[j];}
                            q[j]=std::clamp(-3.141592653589793+6.283185307179586*r,ikOptions.lower[j],ikOptions.upper[j]);
                        }
                    }
                    seeds.push_back(q);goals.push_back(points[i].tcpPose.matrix());owners.push_back(i);
                    // Submit all rows together when they fit the measured device/host capacity.
                    if(seeds.size()==gpuSeedCapacity)flush();
                }
                if(!seeds.empty())flush();return rows;
            };
            if(interiorProbe && !parallelPointIk)return fail("interior_probe_ik_unavailable","Interior probe requires six validated IK lanes; no serial fallback.");

            std::set<std::string> reportedFailures;
            const auto rejectedConnection=[&](const std::vector<double>& a,const std::vector<double>& b) {
                const auto same=[](const auto& x,const auto& y){return x.size()==y.size() && std::equal(x.begin(),x.end(),y.begin(),[](double u,double v){return std::abs(u-v)<=1e-8;});};
                return std::any_of(request.controllerRejectedEdges.begin(),request.controllerRejectedEdges.end(),[&](const auto& edge){return edge.size()==2 && same(a,edge[0]) && same(b,edge[1]);});
            };
            if(!request.requiredFanucConfiguration.empty()) {
                const auto& name=request.requiredFanucConfiguration;
                const std::set<std::string> names={"N U T","N U B","N D T","N D B","F U T","F U B","F D T","F D B"};
                if(!request.controlPointsOnly || !request.independentPointsOnly || !names.count(name) ||
                   !verifiedFanucBranchModel(document,basePath,source.robotId,source.jointNames))
                    return fail("invalid_main_configuration_contract","Main configuration requires independent points and a hash-verified M710 controller model/coupling/ordered joints.");
            }
            const auto branchEligible=[&](const std::vector<double>& q){return fanucBranchEligible(q,request.requiredFanucConfiguration);};
            // The flange safety cone is intentionally disabled.  Single-point
            // coverage must be decided by IK validity and collision checks;
            // the former cone was an additional geometric rejection gate that
            // discarded valid TCP seeds before collision testing.
            const auto flangeInSafetyCone=[&](std::size_t, const std::vector<double>&) { return true; };
            // One immutable evaluation owns a hardware-sized private collision batch engine.
            // No primary runtime is accessed until all lanes have joined.
            const int collisionWorkers=detail::collisionWorkerCount();
            if(!resources->queries || resources->collisionWorkerBudget!=collisionWorkers){
                resources->queries.reset();
                resources->queries=std::make_unique<detail::CdfQueryBatch>(*scene,privateDocument,basePath,sceneRequest,0,false,stop);
                resources->collisionWorkerBudget=collisionWorkers;
            }
            resources->queries->beginEvaluation(stop);
            auto& allCollisionQueries=*resources->queries;
            if(interiorProbe && allCollisionQueries.workerCount()!=static_cast<size_t>(collisionWorkers))return fail("interior_probe_collision_unavailable","Interior probe requires the configured private collision scene budget: "+std::to_string(collisionWorkers));
            if(request.progress)emitProgress(nlohmann::json{{"type","collision_engine_ready"},
                {"engine","cpu_bvh_openmp"},{"workers",allCollisionQueries.workerCount()},
                {"available_logical_threads",detail::availableCollisionProcessors()},
                {"worker_budget_percent",80},{"worker_budget",collisionWorkers},
                {"scope","original_candidates_continuity_rrt_interpolation_replay"},
                {"small_batch_serial_threshold",8}}.dump());
            if(request.singlePointCoverage)
                result.diagnostics.push_back({"single_point_representative_configuration_v1",
                    "Each geometric seed keeps one deterministic IK representative for collision; alternate IK roots are deferred."});
            // Central differences may cross a physical limit; use a one-sided derivative there.
            const auto stateValid = [&](const std::vector<double>& q, bool collisionChecks = true, const detail::BatchStateQuery* measured = nullptr) {
                stateFailure.clear();
                if(stop()) { stateFailure="cancelled"; return false; }
                for(const auto& rejected:request.controllerRejectedJoints) {
                    if(rejected.size()==q.size() && std::equal(q.begin(),q.end(),rejected.begin(),[](double a,double b){return std::abs(a-b)<=1e-8;})) {
                        stateFailure="controller_rejected"; ++result.rejectedStates; return false;
                    }
                }
                for(const auto& rejected:request.controllerCollisionJoints) {
                    if(rejected.size()==q.size() && std::equal(q.begin(),q.end(),rejected.begin(),[](double a,double b){return std::abs(a-b)<=1e-8;})) {
                        stateFailure="controller_collision"; ++result.rejectedStates; return false;
                    }
                }
                detail::BatchStateQuery localMeasurement;
                if(collisionChecks) {
                    if(!measured) {
                        std::vector<detail::BatchStateQuery> samples;
                        try {
                            samples=allCollisionQueries.states({detail::BatchStateTask{q,false,{}}},request.minimumClearance,{},false);
                        } catch(const std::bad_function_call&) {
                            throw std::runtime_error("CPU IK collision callback failed: CdfQueryBatch::states callback invocation");
                        }
                        localMeasurement=samples.front();measured=&localMeasurement;
                    }
                    if(!measured->measured) {stateFailure="not_checked";++result.rejectedStates;return false;}
                    if(!measured->validation.valid) {stateFailure=measured->validation.diagnosticCode;++result.rejectedStates;return false;}
                }
                if(collisionOnly)return true;
                const auto singularityKey=stateKey(q);
                if(stateCacheEnabled){const auto hit=singularityCache.find(singularityKey);if(hit!=singularityCache.end()){
                    ++singularityHits;if(!hit->second){stateFailure="near_singular_state";++result.rejectedStates;}return hit->second;
                }}
                ++singularityMisses;
                const auto origin=fk(q);
                Eigen::MatrixXd jacobian(6,static_cast<Eigen::Index>(dimension));
                for(std::size_t j=0;j<dimension;++j) {
                    auto perturbed=q;
                    const double h=q[j]+1e-5 > ikOptions.upper[j] ? -1e-5 : 1e-5;
                    perturbed[j]+=h;
                    const auto pose=fk(perturbed);
                    jacobian.block<3,1>(0,j)=(pose.translation()-origin.translation())/(h*request.jacobianLengthScale);
                    const Eigen::AngleAxisd rotation(pose.linear()*origin.linear().transpose());
                    jacobian.block<3,1>(3,j)=rotation.axis()*rotation.angle()/h;
                }
                const Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian);
                const bool valid=dimension>=6 && svd.singularValues().allFinite() &&
                    svd.singularValues().minCoeff()>=request.minimumSingularValue;
                if(stateCacheEnabled){if(singularityCache.size()>=32768)singularityCache.clear();singularityCache.emplace(singularityKey,valid);}
                if(!valid) { stateFailure="near_singular_state"; ++result.rejectedStates; }
                return valid;
            };
            // Original points only: collision/clearance/singularity checks happen
            // before advancing IK. Full-path graph and replay retain enumeration.
            const bool streamingPoints=request.controlPointsOnly && request.independentPointsOnly &&
                request.returnCandidates && fixed.empty();
            const bool nativeDenseBatch=streamingPoints && request.compactTransport &&
                request.sparseCollisionOnly && count>10000 && request.nativeGpuIk;
            const bool allConfigurationsBatch=request.nativeAllConfigurationsBatch;
            if(allConfigurationsBatch && (!request.nativeGpuIk || !request.independentPointsOnly ||
                request.sparseCollisionOnly || request.singlePointCoverage || !fixed.empty() || ikOptions.cachedCandidatesOnly))
                return fail("invalid_request","All-configuration batches require fresh independent CUDA IK and full physical gates.");
            struct PointCheck { bool valid; std::string reason; };
            std::vector<std::map<std::vector<double>,PointCheck>> pointChecks(count);
            std::vector<bool> pointPassed(count,false);
            std::size_t streamChecked=0,streamPassed=0;
            std::vector<double> lastAccepted;
            std::size_t lastAcceptedIndex=count;
            std::map<std::size_t,std::vector<double>> selectedPredecessors;
            const auto predecessor=[&](std::size_t i)->std::vector<double> {
                if(!hardPointContinuity || request.pointSearchSourceIndices[i]==0)return {};
                const auto sourceIndex=request.pointSearchSourceIndices[i];
                const auto found=selectedPredecessors.find(sourceIndex-1);
                if(found!=selectedPredecessors.end())return found->second;
                // A predecessor included in this batch supersedes its old snapshot,
                // even when it failed. Never fall back to that stale snapshot.
                if(std::binary_search(request.pointSearchSourceIndices.begin(),request.pointSearchSourceIndices.end(),sourceIndex-1))return {};
                return request.pointSearchPreviousJoints[i];
            };
            const auto continuityReason=[&](std::size_t i,const std::vector<double>& q)->std::string {
                if(!hardPointContinuity)return {};

                if(request.pointSearchSourceIndices[i]!=0) {
                    const auto previous=predecessor(i);
                    if(previous.size()!=q.size())return "predecessor_continuity_pending";
                    for(std::size_t j=0;j<q.size();++j)if(std::abs(q[j]-previous[j])>jointDeltaLimits[j]+1e-10)return "joint_delta_limit";
                }
                return {};
            };
            if(streamingPoints)
                ikOptions.acceptCandidate=[&](std::size_t index, const CartesianIkCandidate& c) {
                    stateFailure.clear();
                    if(!branchEligible(c.joints))return false;
                    // A missing source predecessor cannot be repaired by testing
                    // another physical state at this point. Keep it pending; the
                    // ordinary batched physical pass still measures candidates.
                    if(request.nativeGpuIk && continuityReason(index,c.joints)=="predecessor_continuity_pending")return false;
                    const bool valid=stateValid(c.joints);
                    pointChecks[index][c.joints]={valid,valid?std::string():stateFailure};
                    if(!valid)return false;
                    if(!continuityReason(index,c.joints).empty())return false;
                    if(hardPointContinuity)selectedPredecessors[request.pointSearchSourceIndices[index]]=c.joints;
                    if(std::find(request.ik.branchExpansionPoints.begin(),request.ik.branchExpansionPoints.end(),index)!=request.ik.branchExpansionPoints.end())return false;
                    // A physically valid candidate is kept for later graph checks,
                    // but only a connected candidate may seed greedy continuation.
                    if(!hardPointContinuity && lastAcceptedIndex+1==index && !lastAccepted.empty()) {
                        const double limit=std::min(request.maxJointDelta,6.28318530717958647692-1e-6);
                        for(std::size_t j=0;j<c.joints.size();++j)
                            if(std::abs(c.joints[j]-lastAccepted[j])>(request.maxJointDeltas.empty()?limit:jointDeltaLimits[j]))return false;
                        if(rejectedConnection(lastAccepted,c.joints))return false;
                    }
                    lastAccepted=c.joints;lastAcceptedIndex=index;
                    return true;
                };
            if(request.progress) emitProgress(streamingPoints?"Following joint branch with per-point collision checks":"Enumerating actual-model IK candidates");
            ikOptions.progress=[&](std::size_t done,std::size_t total) {
                if(request.progress) emitProgress("IK point "+std::to_string(done)+"/"+std::to_string(total));
            };
            if(request.returnCandidates && request.progress) ikOptions.layerReady=[&](const CartesianIkLayer& layer) {
                nlohmann::json event={{"type","ik_candidates"},{"point_index",layer.pointIndex},{"time_s",layer.time},
                    {"reused",layer.message.find("Reused")==0},{"continued",layer.message.find("Continued")==0},
                    {"truncated",layer.truncated},{"seed_attempts",layer.seedAttempts},
                    {"validation",streamingPoints?"point_checks_complete; path_pending":"kinematic_only; collision_and_singularity_pending"},{"candidates",nlohmann::json::array()}};
                for(const auto& c:layer.candidates) {
                    nlohmann::json item={{"q_rad",c.joints},{"turns",c.turns},
                        {"position_error_m",c.positionError},{"orientation_error_rad",c.orientationError}};
                    if(streamingPoints) {
                        const auto found=pointChecks.at(layer.pointIndex).find(c.joints);
                        item["valid"]=found!=pointChecks.at(layer.pointIndex).end() && found->second.valid;
                        item["rejection"]=found==pointChecks.at(layer.pointIndex).end()?"not_checked":found->second.reason;
                    }
                    if(streamingPoints && item["valid"].get<bool>()) {
                        const auto connection=continuityReason(layer.pointIndex,c.joints);
                        if(!connection.empty()){item["valid"]=false;item["rejection"]=connection;}
                    }
                    event["candidates"].push_back(std::move(item));
                }
                emitProgress(event.dump());
                if(streamingPoints) {
                    const bool passed=std::any_of(pointChecks[layer.pointIndex].begin(),pointChecks[layer.pointIndex].end(),
                        [&](const auto& entry){return entry.second.valid && continuityReason(layer.pointIndex,entry.first).empty();});
                    pointPassed[layer.pointIndex]=passed;
                    ++streamChecked;if(passed)++streamPassed;
                    emitProgress(nlohmann::json{{"type","point_validation"},{"checked",streamChecked},
                        {"passed",streamPassed},{"total",count},{"point_index",layer.pointIndex},{"point_passed",passed},
                        {"scope","point_candidates_only; continuous_path_and_independent_replay_pending"}}.dump());
                }
            };
            CartesianMultiIkResult ik;
            // Replay on lane-private actual-model robots, never the shared FK cache.
            const auto replayCollisionLayers=[&](CartesianMultiIkResult& batch){
                const auto started=std::chrono::steady_clock::now();
                const int budget=detail::collisionWorkerCount();
                std::vector<std::unique_ptr<robotinstance::RobotInstance>> robots;
                for(int lane=0;lane<budget;++lane){
                    auto robot=std::make_unique<robotinstance::RobotInstance>(runtime->model,"collision-replay-fk");
                    robot->setBaseTransform(runtime->instance->getState().baseTransform);
                    robot->setJoints(runtime->instance->getState().q);robots.push_back(std::move(robot));
                }
                std::vector<std::size_t> evaluations(budget,0);
                timingReporter.setPhase("collision_fk_replay");
                const int workers=detail::coverageHostParallelFor(batch.layers.size(),budget,[&](std::size_t lane,std::size_t i){
                    if(stop())throw std::runtime_error("Collision FK replay cancelled");
                    auto& layer=batch.layers[i];auto& robot=*robots[lane];
                    const auto& target=source.cartesianControlPoints.points.at(layer.pointIndex).tcpPose;
                    for(auto& c:layer.candidates){
                        bool finite=c.joints.size()==dimension;for(const auto q:c.joints)finite=finite && std::isfinite(q);
                        if(!finite){c.tcpPoseValid=false;c.positionError=c.orientationError=std::numeric_limits<double>::infinity();continue;}
                        for(std::size_t j=0;j<dofs.size();++j)robot.setJoint(dofs[j],c.joints[j]);
                        ModelJointCoupling::update(robot);
                        const Eigen::Isometry3d actual=robot.getLinkTransform(request.tcpLinkName)*request.linkFromTcp;
                        c.positionError=(actual.translation()-target.translation()).norm();
                        c.orientationError=Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()));
                        c.tcpPoseMatrix=nativeTcpPoseMatrix(actual);c.tcpPoseValid=actual.matrix().allFinite();++evaluations[lane];
                    }
                    detail::retainDenseIkCandidates(layer.candidates,ikOptions.positionTolerance,ikOptions.orientationTolerance);
                });
                std::size_t total=0;for(const auto n:evaluations)total+=n;fkMisses+=total;
                batch.success=std::all_of(batch.layers.begin(),batch.layers.end(),[](const auto& layer){return !layer.candidates.empty();});
                const auto event=nlohmann::json{{"type","collision_host_fk_profile"},{"workers",workers},{"evaluations",total},
                    {"points",batch.layers.size()},{"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
                result.diagnostics.push_back({"collision_host_fk_profile",event.dump()});if(request.progress)emitProgress(event.dump());
            };
            const auto refineDenseLayers=[&]() {
                if((!request.denseIntervalValidation && !collisionOnly) || !request.nativeGpuIk || stop())return;
                const auto errors=[&](const std::vector<double>& q,const Eigen::Isometry3d& target) {
                    const auto actual=fk(q);
                    return std::make_pair((actual.translation()-target.translation()).norm(),
                        Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear())));
                };
                const auto rank=[&](const auto& error) {
                    const auto [p,r]=error;
                    return std::make_tuple(!(p<=ikOptions.positionTolerance && r<=ikOptions.orientationTolerance),
                        !(p<=.002 && r<=.002),!(p<=.02 && r<=.02),p+.1*r);
                };
                std::vector<Eigen::Matrix4d> goals;
                std::vector<std::vector<double>> seeds;
                std::vector<std::pair<std::size_t,std::size_t>> owners;
                std::vector<std::vector<std::pair<double,double>>> rootErrors(ik.layers.size());
                for(std::size_t i=0;i<ik.layers.size();++i) {
                    const auto& target=source.cartesianControlPoints.points[i].tcpPose;
                    for(std::size_t j=0;j<ik.layers[i].candidates.size();++j) {
                        const auto& q=ik.layers[i].candidates[j].joints;
                        const auto error=errors(q,target);rootErrors[i].push_back(error);
                        const auto [p,r]=error;
                        if(p<=ikOptions.positionTolerance && r<=ikOptions.orientationTolerance)continue;
                        seeds.push_back(q);goals.push_back(target.matrix());owners.emplace_back(i,j);
                    }
                }
                const auto warmRows=seeds.size();
                // Continue from every best-so-far GPU root at the solver's
                // maximum supported iteration budget, rather than treating
                // the engineering floor as convergence. Native-only capacity
                // splitting preserves full CUDA batches.
                const std::size_t capacity=gpuSeedCapacity;
                for(std::size_t begin=0;begin<seeds.size() && !stop();begin+=capacity) {
                    const auto end=std::min(begin+capacity,seeds.size());
                    const auto refined=ikOptions.deviceSeedSolver(
                        std::vector<Eigen::Matrix4d>(goals.begin()+begin,goals.begin()+end),
                        std::vector<std::vector<double>>(seeds.begin()+begin,seeds.begin()+end),1000);
                    if(refined.size()!=end-begin && !stop())throw std::runtime_error("CUDA precision refinement returned incomplete seed rows");
                    for(std::size_t j=0;j<refined.size() && j<end-begin;++j)if(refined[j].size()==6) {
                        const auto [i,k]=owners[begin+j];auto& q=ik.layers[i].candidates[k].joints;
                        const auto& target=source.cartesianControlPoints.points[i].tcpPose;
                        const auto error=errors(refined[j],target);
                        if(rank(error)<rank(rootErrors[i][k])){q=refined[j];rootErrors[i][k]=error;}
                    }
                }
                std::vector<std::size_t> poor;
                std::vector<robottrajectory::TimedCartesianPoint> retryPoints;
                for(std::size_t i=0;i<ik.layers.size();++i) {
                    const bool precise=std::any_of(rootErrors[i].begin(),rootErrors[i].end(),[](const auto& error) {
                        const auto [p,r]=error;return p<=.002 && r<=.002;
                    });
                    if(!precise){poor.push_back(i);retryPoints.push_back(source.cartesianControlPoints.points[i]);}
                }
                if(!poor.empty() && !stop()) {
                    // Retry only insufficiently accurate poses, with 64 full
                    // deterministic starts and 1000 iterations per start.
                    const auto retry=gpuPoseRoots(retryPoints,ikOptions.model.seedJoints,1000,63);
                    for(std::size_t k=0;k<poor.size();++k)for(const auto& q:retry[k]) {
                        CartesianIkCandidate c;c.joints=q;c.turns.assign(6,0);
                        ik.layers[poor[k]].candidates.push_back(std::move(c));
                    }
                }
                std::vector<std::size_t> lastResort;
                retryPoints.clear();
                for(const auto i:poor) {
                    const auto& target=source.cartesianControlPoints.points[i].tcpPose;
                    const bool precise=std::any_of(ik.layers[i].candidates.begin(),ik.layers[i].candidates.end(),[&](const auto& c) {
                        const auto [p,r]=errors(c.joints,target);return p<=.002 && r<=.002;
                    });
                    if(!precise){lastResort.push_back(i);retryPoints.push_back(source.cartesianControlPoints.points[i]);}
                }
                if(!lastResort.empty() && !stop()) {
                    // Exhaust the current public 4096-start search contract
                    // only for the remaining inaccurate poses. Native CUDA
                    // submissions still use the full seed-row capacity.
                    const auto retry=gpuPoseRoots(retryPoints,ikOptions.model.seedJoints,1000,4095);
                    for(std::size_t k=0;k<lastResort.size();++k)for(const auto& q:retry[k]) {
                        CartesianIkCandidate c;c.joints=q;c.turns.assign(6,0);
                        ik.layers[lastResort[k]].candidates.push_back(std::move(c));
                    }
                }
                std::size_t analyticAdded=0;
                if(directGeo.valid && !lastResort.empty() && !stop()) {
                    // The existing verified analytic supplement must also see
                    // inaccurate GPU roots, rather than only empty GPU rows.
                    // directIkGeoRoots replays exact FK and physical bounds.
                    const auto direct=directIkGeoRoots(retryPoints);
                    for(std::size_t k=0;k<lastResort.size();++k)for(const auto& q:direct[k]) {
                        CartesianIkCandidate c;c.joints=q;c.turns.assign(6,0);
                        ik.layers[lastResort[k]].candidates.push_back(std::move(c));++analyticAdded;
                    }
                }
                if(request.progress)emitProgress(nlohmann::json{{"type","collision_ik_precision_refinement"},
                    {"scope",request.denseIntervalValidation?"dense_samples":"controls"},
                    {"warm_seed_rows",warmRows},{"retry_poses",poor.size()},{"retry_seeds_per_pose",64},
                    {"last_resort_poses",lastResort.size()},{"last_resort_seeds_per_pose",4096},
                    {"analytic_exact_roots_added",analyticAdded},
                    {"iterations_per_seed",1000},{"preferred_position_m",.002},{"preferred_orientation_rad",.002},
                    {"fallback_position_m",.02},{"fallback_orientation_rad",.02}}.dump());
            };
            timing("scene_setup");
            if(request.nativeGpuIk && fixed.empty() && !ikOptions.cachedCandidatesOnly && !nativeIkCacheComplete) {
                // Keep GPU numerical roots separate from validated cached branches.
                // They enter only fresh search after cache/ordered tracking fail.
                ikOptions.devicePoseCandidates=gpuPoseRoots(source.cartesianControlPoints.points,ikOptions.model.seedJoints,ikOptions.maxIterations,ikOptions.seedCount);
                // Retry only poses with no GPU root. Each retry uses a new,
                // deterministic Halton seed pair and is still submitted as one
                // native batch for that unresolved subset. This provides up to
                // eight fixed numerical starts without using endpoint joints.
                if(nativeDenseBatch) {
                    const int originalOffset=ikOptions.seedOffset;
                    std::vector<std::size_t> missing;
                    for(std::size_t i=0;i<ikOptions.devicePoseCandidates.size();++i)
                        if(ikOptions.devicePoseCandidates[i].empty())missing.push_back(i);
                    for(int pass=1;pass<4 && !missing.empty();++pass) {
                        std::vector<robottrajectory::TimedCartesianPoint> retryPoints;
                        retryPoints.reserve(missing.size());
                        for(const auto index:missing)retryPoints.push_back(source.cartesianControlPoints.points[index]);
                        ikOptions.seedOffset=originalOffset+pass*2;
                        const auto retry=gpuPoseRoots(retryPoints,ikOptions.model.seedJoints,ikOptions.maxIterations,ikOptions.seedCount);
                        for(std::size_t k=0;k<missing.size();++k) {
                            auto& dst=ikOptions.devicePoseCandidates[missing[k]];
                            for(const auto& q:retry[k])if(!std::any_of(dst.begin(),dst.end(),[&](const auto& v){
                                return v.size()==q.size() && std::equal(v.begin(),v.end(),q.begin(),[&](double a,double b){return std::abs(a-b)<ikOptions.duplicateTolerance;});
                            }))dst.push_back(q);
                        }
                        missing.clear();
                        for(std::size_t i=0;i<ikOptions.devicePoseCandidates.size();++i)
                            if(ikOptions.devicePoseCandidates[i].empty())missing.push_back(i);
                    }
                    if(directGeo.valid && !missing.empty()) {
                        std::vector<robottrajectory::TimedCartesianPoint> directPoints;
                        directPoints.reserve(missing.size());
                        for(const auto index:missing)directPoints.push_back(source.cartesianControlPoints.points[index]);
                        const auto direct=directIkGeoRoots(directPoints);
                        std::size_t added=0;
                        for(std::size_t k=0;k<missing.size();++k) {
                            auto& dst=ikOptions.devicePoseCandidates[missing[k]];
                            for(const auto& q:direct[k]) { dst.push_back(q); ++added; }
                        }
                        result.diagnostics.push_back({"ik_geo_direct_retry_v1",
                            nlohmann::json{{"input_poses",missing.size()},{"added_roots",added}}.dump()});
                    }
                    ikOptions.seedOffset=originalOffset;
                }
                // Ordered native acceptance may request extra GPU tracking seeds.
                // A missing GPU root remains unresolved, never a CPU fallback.
            }
            if(nativeDenseBatch || allConfigurationsBatch) {
                // gpuPoseRoots above already solved every dense TCP pose in
                // hardware-sized CUDA submissions. Reuse those roots directly;
                // invoking the regular point solver here would issue one more
                // GPU request per pose and defeat the native interval contract.
                ik.source=source;
                ik.layers.resize(count);
                ik.success=true;
                for(std::size_t i=0;i<count;++i) {
                    auto& layer=ik.layers[i];
                    layer.pointIndex=i;
                    layer.time=source.cartesianControlPoints.points[i].time;
                    if(i<ikOptions.devicePoseCandidates.size()) {
                        for(const auto& q:ikOptions.devicePoseCandidates[i]) {
                            CartesianIkCandidate candidate;
                            candidate.joints=q;
                            candidate.turns.assign(6,0);
                            layer.candidates.push_back(std::move(candidate));
                        }
                    }
                    if(layer.candidates.empty())ik.success=false;
                }
                if(verifiedFanucBranchModel(document,basePath,source.robotId,source.jointNames)) {
                    const auto branches=detail::completeM710WristBranches(source,ik,ikOptions);
                    if(branches.cancelled)return fail("cancelled","Dense M710 branch completion cancelled.");
                    result.diagnostics.push_back({"dense_m710_branch_completion_v1",
                        nlohmann::json{{"added_candidates",branches.added},{"affected_layers",branches.affectedLayers},
                            {"limit_rejected",branches.limitRejected},{"fk_rejected",branches.fkRejected},
                            {"truncated_layers",branches.truncatedLayers}}.dump()});
                }
                // A device good mask is not an actual-model FK certificate.
                // Replay every dense root, including branch completion, before
                // it can reach collision classification or the joint chain.
                if(!allConfigurationsBatch)refineDenseLayers();
                replayCollisionLayers(ik);
                result.diagnostics.push_back({"native_dense_gpu_batch_v1",
                    "All dense TCP poses solved by one native GPU batch sequence; per-pose IK replay disabled."});
                if(request.progress)emitProgress(nlohmann::json{{"type","native_dense_gpu_batch"},{"points",count},{"submission_metrics","see_acceleration_profile_actual_gpu_calls"}}.dump());
            }
            else if(fixed.empty() && streamingPoints && !hardPointContinuity && request.pointSearchAttempts==0 && count>=8 && parallelPointIk && !ikOptions.planWholeTrajectoryTurns) {
                // Independent pose batches use the already cross-checked actual-model chains.
                // No scene/collision callback is invoked concurrently. Every returned root
                // is replayed below with original scene FK before ordinary collision gates.
                const auto started=std::chrono::steady_clock::now();
                ik.source=source;ik.layers.resize(count);ik.success=true;
                std::atomic<bool> cancelBatch{false};std::vector<std::future<void>> lanes;
                std::mutex batchPreviewMutex;std::vector<double> batchPreview;
                auto lastBatchPreview=std::chrono::steady_clock::now()-std::chrono::seconds(1);
                const auto presentBatchPreview=[&]() {
                    if(!request.progress)return;
                    const auto now=std::chrono::steady_clock::now();
                    if(now-lastBatchPreview<std::chrono::milliseconds(16))return;
                    std::vector<double> q;
                    {std::lock_guard<std::mutex> guard(batchPreviewMutex);q.swap(batchPreview);}
                    if(!q.empty()){emitProgress(nlohmann::json{{"type","preview_state"},{"q_rad",q},{"phase","candidate_ik"}}.dump());lastBatchPreview=now;}
                };
                for(int lane=0;lane<6;++lane) {
                    auto options=ikOptions;const auto chain=fastChains[lane];
                    options.model.worldForwardKinematics=[chain](const auto& q){return chain->forward(q);};
                    options.model.worldGeometricJacobian=[chain](const auto& q,const auto& tcp,auto& jac){return chain->jacobian(q,tcp,jac);};
                    options.parallelModels.clear();options.acceptCandidate={};options.progress={};options.layerReady={};options.turnPlanningProgress={};options.planWholeTrajectoryTurns=false;
                    options.cancelled=[&cancelBatch](){return cancelBatch.load();};
                    options.cachedCandidates.clear();options.preferredJoints.clear();options.neighbourSeeds.clear();options.branchExpansionPoints.clear();
                    lanes.push_back(std::async(std::launch::async,[&,lane,options]() mutable {
                        StoredMotionPlan local;local.robotId=source.robotId;local.jointNames=source.jointNames;local.cartesianControlPoints.points.resize(1);
                        for(std::size_t i=lane;i<count && !cancelBatch.load();i+=6) {
                            local.cartesianControlPoints.points[0]=source.cartesianControlPoints.points[i];
                            options.cachedCandidates=i<ikOptions.cachedCandidates.size()?std::vector<std::vector<std::vector<double>>>{ikOptions.cachedCandidates[i]}:std::vector<std::vector<std::vector<double>>>{};
                            options.preferredJoints=i<ikOptions.preferredJoints.size()?std::vector<std::vector<double>>{ikOptions.preferredJoints[i]}:std::vector<std::vector<double>>{};
                            options.neighbourSeeds=i<ikOptions.neighbourSeeds.size()?std::vector<std::vector<std::vector<double>>>{ikOptions.neighbourSeeds[i]}:std::vector<std::vector<std::vector<double>>>{};
                            options.devicePoseCandidates=i<ikOptions.devicePoseCandidates.size()?std::vector<std::vector<std::vector<double>>>{ikOptions.devicePoseCandidates[i]}:std::vector<std::vector<std::vector<double>>>{};
                            options.model.seedJoints=options.preferredJoints.empty()?ikOptions.model.seedJoints:options.preferredJoints.front();
                            options.branchExpansionPoints=std::find(ikOptions.branchExpansionPoints.begin(),ikOptions.branchExpansionPoints.end(),i)!=ikOptions.branchExpansionPoints.end()?std::vector<std::size_t>{0}:std::vector<std::size_t>{};
                            auto result=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(local,options);
                            CartesianIkLayer layer;if(!result.layers.empty())layer=std::move(result.layers.front());
                            if(!layer.candidates.empty()){std::lock_guard<std::mutex> guard(batchPreviewMutex);batchPreview=layer.candidates.front().joints;}
                            layer.pointIndex=i;layer.time=source.cartesianControlPoints.points[i].time;ik.layers[i]=std::move(layer);
                        }
                    }));
                }
                std::exception_ptr error;
                for(auto& lane:lanes) {
                    while(lane.wait_for(std::chrono::milliseconds(2))!=std::future_status::ready){if(stop())cancelBatch.store(true);presentBatchPreview();}
                    try{lane.get();}catch(...){cancelBatch.store(true);if(!error)error=std::current_exception();}
                }
                presentBatchPreview();
                if(error)std::rethrow_exception(error);
                ik.cancelled=stop();ik.success=!ik.cancelled;
                for(std::size_t i=0;i<count;++i) {
                    if(stop())return fail("cancelled","Independent batch cancelled before root replay.",false);
                    auto& layer=ik.layers[i];const auto& target=source.cartesianControlPoints.points[i].tcpPose;
                    layer.candidates.erase(std::remove_if(layer.candidates.begin(),layer.candidates.end(),[&](const auto& c){const auto actual=fk(c.joints);const double p=(actual.translation()-target.translation()).norm(),r=Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()));return p>std::max(ikOptions.positionTolerance+1e-10,0.02) || r>std::max(ikOptions.orientationTolerance+1e-10,0.2);}),layer.candidates.end());
                    if(layer.candidates.empty())ik.success=false;
                }
                result.diagnostics.push_back({"independent_pose_batch_ik_v1","Six validated actual-model IK lanes; original-scene FK replay and unchanged collision/singularity gates; no branch acceptance bypass."});
                if(request.progress)emitProgress(nlohmann::json{{"type","independent_pose_batch_ik"},{"workers",6},{"points",count},{"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}}.dump());
            }
            else if(fixed.empty()) ik=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(source,ikOptions);
            else {
                ik.source=source; ik.success=true;
                for(std::size_t i=0;i<fixed.size();++i) {
                    const auto actual=fk(fixed[i].q); const auto& target=source.cartesianControlPoints.points[i].tcpPose;
                    const bool originalTime=std::any_of(controls.begin(),controls.end(),[&](const auto& p){return std::abs(p.time-fixed[i].time)<=1e-10;});
                    if((originalTime || !jointAt(fixed[i].time)) &&
                       ((actual.translation()-target.translation()).norm()>request.maximumTcpPositionDeviation ||
                       Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()))>request.maximumTcpOrientationDeviation))
                        return fail("replay_tcp_deviation","Supplied joint path does not match the source TCP targets.");
                    CartesianIkLayer layer; layer.pointIndex=i; layer.time=fixed[i].time;
                    CartesianIkCandidate c; c.joints=fixed[i].q; c.turns.resize(6);
                    c.tcpPoseMatrix=nativeTcpPoseMatrix(actual);c.tcpPoseValid=actual.matrix().allFinite();
                    layer.candidates.push_back(c);
                    ik.layers.push_back(layer);
                }
            }
            if(nativeIkCacheEnabled) {
                std::lock_guard<std::mutex> lock(request.candidateCache->mutex);
                for(const auto& layer:ik.layers) {
                    if(layer.pointIndex>=count || layer.candidates.empty())continue;
                    auto& entry=request.candidateCache->ik[nativeIkKey(layer.pointIndex)];
                    entry.roots.clear();
                    for(const auto& c:layer.candidates)if(c.joints.size()==dimension)entry.roots.push_back(c.joints);
                    if(!entry.roots.empty()) {
                        entry.preferred=entry.roots.front();
                        entry.neighbours.clear();
                        if(entry.roots.size()>1)entry.neighbours.push_back(entry.roots[1]);
                    }
                }
            }
            if(fixed.empty() && !request.independentPointsOnly && !interiorProbe &&
               verifiedFanucBranchModel(document,basePath,source.robotId,source.jointNames)) {
                // Complete every cached layer before the full physical pass and graph.
                // A successful cached root is not evidence that all wrist branches exist.
                const auto completed=detail::completeM710WristBranches(source,ik,ikOptions);
                if(completed.cancelled)return fail("cancelled","Same-TCP branch completion cancelled.");
                const auto evidence=nlohmann::json{{"version",1},{"added_candidates",completed.added},
                    {"affected_points",completed.affectedLayers},{"limit_rejected",completed.limitRejected},
                    {"fk_rejected",completed.fkRejected},{"truncated_layers",completed.truncatedLayers},
                    {"scope","kinematic_proposals; physical_and_full_path_validation_required"}};
                result.diagnostics.push_back({"same_tcp_wrist_completion_v1",evidence.dump()});
                if(request.progress)emitProgress(nlohmann::json{{"type","same_tcp_wrist_completion"},{"report",evidence}}.dump());
            }
            if(!request.requiredFanucConfiguration.empty()) {
                const auto filterStarted=std::chrono::steady_clock::now();std::size_t before=0,after=0;
                for(auto& layer:ik.layers) {before+=layer.candidates.size();
                    layer.candidates.erase(std::remove_if(layer.candidates.begin(),layer.candidates.end(),
                        [&](const auto& c){return !branchEligible(c.joints);}),layer.candidates.end());after+=layer.candidates.size();}
                if(request.progress)emitProgress(nlohmann::json{{"type","operation_timing"},{"operation","main_branch_prefilter"},
                    {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-filterStarted).count()},
                    {"required_configuration",request.requiredFanucConfiguration},{"candidates_before",before},{"candidates_after",after}}.dump());
                result.diagnostics.push_back({"main_branch_prefilter_v1","Required FANUC branch and model/coupling hashes verified; only eligible roots proceed to full physical gates."});
            }
            if((request.denseIntervalValidation || collisionOnly) && !nativeDenseBatch) {
                refineDenseLayers();
                ik.success=true;
                replayCollisionLayers(ik);
            }
            // A late GPU/Geo retry or approximate-root replay can add a valid
            // candidate after the numerical solver assigned its initial layer
            // message. Do not leave the stale "No valid root" text attached to
            // a layer that now contains a finite, FK-validated root.
            for(auto& layer : ik.layers) {
                if(!layer.candidates.empty() && layer.message == "No valid root found within search budget/range.") {
                    layer.message = "Approximate numerical candidate retained; collision validation pending.";
                }
            }
            // All collision-only controls and dense scans share the same policy;
            // coverage must stay disabled during verification to keep poses fixed.
            if(detail::useSingleCollisionRepresentative(request.independentPointsOnly,collisionOnly,request.singlePointCoverage,!fixed.empty())) {
                timingReporter.setPhase("representative_selection");
                std::vector<std::size_t> before(ik.layers.size());
                const auto started=std::chrono::steady_clock::now();
                const bool fanuc=verifiedFanucBranchModel(document,basePath,source.robotId,source.jointNames);
                const std::function<std::string(const CartesianIkCandidate&)> configuration=[&](const CartesianIkCandidate& c){
                    if(fanuc){try{return m710ControllerConfiguration(c.joints).substr(0,5);}catch(...){return std::string();}}
                    if(c.configuration.available)return std::to_string(c.configuration.shoulder)+":"+std::to_string(c.configuration.elbow)+":"+std::to_string(c.configuration.wrist);
                    return std::string();
                };
                auto preferred=request.collisionPreferredConfiguration;
                auto reference=request.collisionConfigurationReferenceJoints.empty()?ikOptions.model.seedJoints:request.collisionConfigurationReferenceJoints;
                // One provisional vote per original pose, never one vote per IK root.
                // Freeze this majority in the workflow request before any search.
                std::map<std::string,std::size_t> votes;
                if(preferred.empty()) {
                    for(const auto& layer:ik.layers){auto one=layer.candidates;
                        detail::retainCollisionRepresentative(one,reference,ikOptions.lower,ikOptions.upper,ikOptions.positionTolerance,ikOptions.orientationTolerance);
                        if(!one.empty()){const auto key=configuration(one.front());if(!key.empty())++votes[key];}
                    }
                    std::size_t maximum=0;for(const auto& entry:votes)if(entry.second>maximum){preferred=entry.first;maximum=entry.second;}
                    if(!preferred.empty())for(const auto& layer:ik.layers){
                        auto one=layer.candidates;detail::retainCollisionRepresentative(one,reference,ikOptions.lower,ikOptions.upper,
                            ikOptions.positionTolerance,ikOptions.orientationTolerance,preferred,configuration);
                        if(!one.empty() && configuration(one.front())==preferred){reference=one.front().joints;break;}
                    }
                }
                const auto preference=nlohmann::json{{"configuration",preferred},{"reference_joints",reference},{"votes",votes},
                    {"policy","initial_control_majority_soft_preference_v1"}};
                result.diagnostics.push_back({"collision_main_configuration_v1",preference.dump()});
                if(request.progress)emitProgress(nlohmann::json{{"type","collision_main_configuration"},{"preference",preference}}.dump());
                const int workers=detail::coverageHostParallelFor(ik.layers.size(),detail::collisionWorkerCount(),[&](std::size_t,std::size_t i){
                    if(stop())throw std::runtime_error("Representative selection cancelled");
                    auto& candidates=ik.layers[i].candidates;before[i]=candidates.size();
                    detail::retainCollisionRepresentative(candidates,reference,ikOptions.lower,ikOptions.upper,
                        ikOptions.positionTolerance,ikOptions.orientationTolerance,preferred,configuration);
                });
                std::size_t roots=0,retained=0;for(std::size_t i=0;i<before.size();++i){roots+=before[i];retained+=ik.layers[i].candidates.size();}
                const auto event=nlohmann::json{{"type","collision_representative_selection"},{"policy","one_fk_valid_root_per_pose_v1"},
                    {"scope",request.denseIntervalValidation?"dense_samples":request.singlePointCoverage?"coverage":"controls"},
                    {"points",ik.layers.size()},{"roots_before",roots},{"roots_after",retained},{"ik_failed_points",ik.layers.size()-retained},
                    {"workers",workers},{"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
                result.diagnostics.push_back({"collision_representative_selection_v1",event.dump()});
                if(request.progress)emitProgress(event.dump());
            }
            timing("ik",ik.layers.size());
            currentPhase="post_ik_candidate_replay";
            result.turnPlan=ik.turnPlan;
            for(const auto& layer : ik.layers) { result.candidateCounts.push_back(layer.candidates.size()); }
            result.safeCandidateCounts.assign(ik.layers.size(), 0);
            result.safeThetaHistogram.assign(ik.layers.size(), std::vector<std::size_t>(81, 0));
            result.safePhiHistogram.assign(ik.layers.size(), std::vector<std::size_t>(120, 0));
            result.safeDistanceHistogram.assign(ik.layers.size(), std::vector<std::size_t>(11, 0));
            result.safeClearanceHistogram.assign(ik.layers.size(), std::vector<std::size_t>(41, 0));
            result.safeRollHistogram.assign(ik.layers.size(), std::vector<std::size_t>(45, 0));
            const auto recordSafeCandidateParameters=[&](std::size_t pointIndex,const Eigen::Isometry3d& sourcePose,const Eigen::Isometry3d& candidatePose,double distance,double clearance) {
                if(pointIndex>=result.safeThetaHistogram.size()) return;
                constexpr double pi=3.14159265358979323846;
                const Eigen::Vector3d axis=request.sprayAxis.normalized();
                const Eigen::Vector3d v0=sourcePose.linear()*axis;
                // Use the TCP spray-axis direction as the spherical direction.
                // The local x basis supplies the same azimuth convention as
                // SinglePointSeedGrid; phi is folded into [0,360).
                Eigen::Vector3d e1=sourcePose.linear().col(0)-sourcePose.linear().col(0).dot(v0)*v0;
                if(e1.norm()<1e-9) e1=sourcePose.linear().col(1)-sourcePose.linear().col(1).dot(v0)*v0;
                if(e1.norm()<1e-9) return;
                e1.normalize(); const Eigen::Vector3d e2=v0.cross(e1).normalized();
                const Eigen::Vector3d v=candidatePose.linear()*axis;
                const double theta=std::acos(std::clamp(v0.dot(v),-1.0,1.0))*180.0/pi;
                const double phi=std::fmod(std::atan2(v.dot(e2),v.dot(e1))*180.0/pi+360.0,360.0);
                const auto ti=std::min<std::size_t>(80,static_cast<std::size_t>(std::llround(theta)));
                const auto ph=std::min<std::size_t>(119,static_cast<std::size_t>(std::floor(phi/3.0)));
                result.safeThetaHistogram[pointIndex][ti]++;
                result.safePhiHistogram[pointIndex][ph]++;
                const double d0=pointIndex<request.sprayDistances.size()?request.sprayDistances[pointIndex]:distance;
                const double lo=pointIndex<request.pointSearchMinDistances.size()?request.pointSearchMinDistances[pointIndex]:d0;
                const double di=std::clamp(std::llround((distance-lo)/0.005),0LL,10LL);
                result.safeDistanceHistogram[pointIndex][static_cast<std::size_t>(di)]++;
                if(std::isfinite(clearance) && clearance>=0.0) {
                    const auto ci=std::clamp<long long>(std::llround(clearance*1000.0/0.5),0,40);
                    result.safeClearanceHistogram[pointIndex][static_cast<std::size_t>(ci)]++;
                }
                const Eigen::AngleAxisd aa(sourcePose.linear().transpose()*candidatePose.linear());
                double roll=aa.angle()*aa.axis().dot(axis)*180.0/pi;
                roll=std::clamp(roll,-65.0,65.0);
                const auto ri=std::clamp<long long>(std::llround((roll+65.0)/3.0),0,44);
                result.safeRollHistogram[pointIndex][static_cast<std::size_t>(ri)]++;
            };
            const auto snapshotCandidateIk=[&]() {
                result.candidateLayers=ik.layers;
                result.candidateIkValid.clear();
                for(const auto& layer:ik.layers) {
                    std::vector<bool> flags;
                    for(const auto& c:layer.candidates) {
                        bool valid=c.joints.size()==dimension && c.tcpPoseValid &&
                            std::isfinite(c.positionError) && std::isfinite(c.orientationError) &&
                            c.positionError>=0. && c.orientationError>=0. &&
                            c.positionError<=std::max(ikOptions.positionTolerance,.02) &&
                            c.orientationError<=std::max(ikOptions.orientationTolerance,.02);
                        for(std::size_t j=0;valid && j<dimension;++j)
                            valid=std::isfinite(c.joints[j]) && c.joints[j]>=ikOptions.lower[j]-1e-9 &&
                                c.joints[j]<=ikOptions.upper[j]+1e-9;
                        if(valid) {
                            const auto actual=fk(c.joints);
                            const Eigen::Map<const Eigen::Matrix4d> stored(c.tcpPoseMatrix.data());
                            valid=actual.matrix().allFinite() && stored.allFinite() &&
                                (actual.matrix()-stored).cwiseAbs().maxCoeff()<1e-8;
                        }
                        flags.push_back(valid);
                    }
                    result.candidateIkValid.push_back(std::move(flags));
                }
            };
            if(request.returnCandidates)snapshotCandidateIk();
            if(!ik.success && (!request.independentPointsOnly || ik.cancelled)) { return fail(ik.cancelled?"cancelled":"ik_search_failed",ik.message,!ik.cancelled); }
            if(request.continuityPolicy!="source_time_velocity" && request.continuityPolicy!="geometric_no_flip")
                return fail("invalid_request","Unknown continuity policy");
            const bool geometric=request.continuityPolicy=="geometric_no_flip";
            const auto jointMotion=[&](std::size_t index) { return jointAt(source.cartesianControlPoints.points[index].time); };
            const double jointDeltaLimit=*std::max_element(jointDeltaLimits.begin(),jointDeltaLimits.end());
            // Added replay samples cannot hide a full turn between immutable control times.
            if(!fixed.empty()) {
                std::vector<double> previous;
                for(const auto& control:controls) {
                    const auto it=std::find_if(fixed.begin(),fixed.end(),[&](const auto& p){return std::abs(p.time-control.time)<=1e-10;});
                    if(it==fixed.end()) return fail("invalid_validation","Missing original control time");
                    if(!collisionOnly && !interiorProbe && !previous.empty()) for(std::size_t j=0;j<dimension;++j)
                        if(std::abs(it->q[j]-previous[j])>jointDeltaLimits[j])
                            return fail("joint_delta_limit","Replay exceeds unwrapped control-to-control joint limit");
                    previous=it->q;
                }
            }
            currentPhase="graph_setup";
            LayeredIkGraphOptions graph;
            if(request.continuousPathCount<1 || request.continuousPathCount>30)
                return fail("invalid_path_count","continuous_path_count must be 1..30");
            graph.jointWeights=request.jointWeights;
            graph.maxPaths=request.continuousPathCount; graph.maxJointDelta=jointDeltaLimit; graph.maxJointDeltas=jointDeltaLimits;
            graph.progress=[&](std::size_t done,std::size_t total) {
                if(request.progress)emitProgress(nlohmann::json{{"type","graph_progress"},{"done",done},{"total",total}}.dump());
            };
            graph.maxJointVelocities=request.maxJointVelocities; graph.cancelled=stop;
            if(!collisionOnly && graph.maxJointVelocities.empty() && !geometric) {
                for(const auto& bound:scene->jointBounds()) {
                    if(!positive(bound.maxVelocity)) { return fail("velocity_limits_required","Supply velocity limits when the model has none."); }
                    graph.maxJointVelocities.push_back(bound.maxVelocity);
                }
            } else if(graph.maxJointVelocities.size()==dimension) {
                for(std::size_t j=0;j<dimension;++j) {
                    const auto limit=scene->jointBounds()[j].maxVelocity;
                    if(positive(limit)) graph.maxJointVelocities[j]=std::min(graph.maxJointVelocities[j],limit);
                }
            }
            bool deferEdgeFailures=false;
            std::map<std::size_t,std::vector<std::string>> deferredEdgeFailures;
            const auto reportFailure=[&](std::size_t index,const std::string& reason) {
                if(deferEdgeFailures){deferredEdgeFailures[index].push_back(reason);return;}
                if(!reason.empty() && reportedFailures.insert(reason).second) {
                    result.diagnostics.push_back({reason,"First rejected candidate/sample at zero-based point/segment " + std::to_string(index)});
                }
            };
            graph.nodeAdmissible=[&](std::size_t index,const CartesianIkCandidate& c) {
                if(request.returnCandidates && index<result.candidateRejections.size()) {
                    const auto& candidates=ik.layers.at(index).candidates;
                    const auto found=std::find_if(candidates.begin(),candidates.end(),[&](const auto& v){return &v==&c;});
                    if(found!=candidates.end()) {
                        const auto& reason=result.candidateRejections[index].at(static_cast<std::size_t>(found-candidates.begin()));
                        if(!reason.empty()) reportFailure(index,reason);
                        return reason.empty();
                    }
                }
                const bool valid=stateValid(c.joints); if(!valid) reportFailure(index,stateFailure); return valid;
            };
            const auto measuredPenetration=[&]() {
                double depth=0;
                for(const auto& id:request.collisionDetectorIds) {
                    const auto* measured=scene->collisionRuntime().resultOf(id);
                    if(measured && measured->inCollision())for(const auto& contact:measured->contacts)
                        if(std::isfinite(contact.penetrationDepth) && contact.penetrationDepth>depth)depth=contact.penetrationDepth;
                }
                return depth>0?depth:std::numeric_limits<double>::quiet_NaN();
            };
            if(request.returnCandidates) {
                std::size_t checkedPoints=0,passedPoints=0;
                std::size_t reusedCandidates=0,freshCandidates=0;
                auto cache=request.candidateCache;
                const bool cacheEnabled=cache && !request.candidateCacheContext.empty() && request.controlPointsOnly &&
                    fixed.empty() && !request.workpiece;
                std::unique_lock<std::mutex> cacheLock;
                if(cacheEnabled) {
                    cacheLock=std::unique_lock<std::mutex>(cache->mutex);
                    if(cache->context!=request.candidateCacheContext){cache->passed.clear();cache->context=request.candidateCacheContext;}
                }
                const auto cacheKey=[&](const std::vector<double>& q) {
                    nlohmann::json key={{"q",q},{"robot",request.plan.robotId},{"joints",request.plan.jointNames},
                        {"ignore_joint_limits",request.ignoreJointLimits},
                        {"detectors",request.collisionDetectorIds},{"clearance",request.minimumClearance},{"clearance_enabled",request.minimumClearanceEnabled},
                        {"singular",request.minimumSingularValue},{"sparse_collision_only",collisionOnly},{"jacobian_scale",request.jacobianLengthScale},
                        {"controller_rejected",request.controllerRejectedJoints},{"controller_collision",request.controllerCollisionJoints},
                        {"lower",ikOptions.lower},{"upper",ikOptions.upper},{"tcp_link",request.tcpLinkName}};
                    key["tcp"]=std::vector<double>(request.linkFromTcp.matrix().data(),request.linkFromTcp.matrix().data()+16);
                    return key.dump();
                };
                // Measure candidates in one native batch, preserving original
                // order for feedback and keeping mutable runtimes lane-local.
                if(request.pointSearchRefineFeasible)for(auto& layer:ik.layers) {
                    const auto i=layer.pointIndex;
                    if(i>=ikOptions.preferredJoints.size())continue;
                    const auto& anchor=ikOptions.preferredJoints[i];
                    const auto cost=[&](const CartesianIkCandidate& candidate) {
                        if(candidate.joints.size()!=anchor.size())return std::numeric_limits<double>::infinity();
                        double value=0;for(std::size_t j=0;j<anchor.size();++j)value+=std::pow(candidate.joints[j]-anchor[j],2);
                        return value;
                    };
                    // Equivalent cached Cartesian roots retain the existing winding
                    // before considering alternatives; no candidate is discarded.
                    std::stable_sort(layer.candidates.begin(),layer.candidates.end(),[&](const auto& a,const auto& b){return cost(a)<cost(b);});
                }
                timingReporter.setPhase("collision_task_packing");
                const auto packStarted=std::chrono::steady_clock::now();
                std::vector<std::size_t> taskOffsets(ik.layers.size()+1,0);
                std::vector<std::vector<std::size_t>> initialIndices(ik.layers.size());
                const auto reusedIndex=std::numeric_limits<std::size_t>::max();
                // Preserve the existing exact-cache omission contract. Only the
                // per-layer packing below is parallel; cache state is read-only.
                for(std::size_t li=0;li<ik.layers.size();++li){
                    const auto& layer=ik.layers[li];auto& mapping=initialIndices[li];mapping.resize(layer.candidates.size());
                    auto next=taskOffsets[li];
                    for(std::size_t ci=0;ci<layer.candidates.size();++ci)
                        mapping[ci]=cacheEnabled && !request.singlePointCoverage && cache->passed.count(cacheKey(layer.candidates[ci].joints))?reusedIndex:next++;
                    taskOffsets[li+1]=next;
                }
                std::vector<detail::BatchStateTask> initialTasks(taskOffsets.back());
                const int packWorkers=detail::coverageHostParallelFor(ik.layers.size(),detail::collisionWorkerCount(),[&](std::size_t,std::size_t li){
                    if(stop())throw std::runtime_error("Collision task packing cancelled");
                    const auto& layer=ik.layers[li];const auto& mapping=initialIndices[li];
                    for(std::size_t ci=0;ci<layer.candidates.size();++ci){
                        const auto ti=mapping[ci];if(ti==reusedIndex)continue;
                        const auto& candidate=layer.candidates[ci];
                        auto& task=initialTasks[ti];task.joints=candidate.joints;
                        if(streamingPoints){const auto found=pointChecks.at(layer.pointIndex).find(candidate.joints);
                            if(found!=pointChecks.at(layer.pointIndex).end()){task.known=true;task.validation=found->second.valid?StateValidationResult::success():StateValidationResult::failure(found->second.reason,found->second.reason);}}
                    }
                });
                if(request.progress)emitProgress(nlohmann::json{{"type","collision_task_pack_profile"},{"workers",packWorkers},
                    {"tasks",initialTasks.size()},{"points",ik.layers.size()},
                    {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-packStarted).count()}}.dump());
                auto& queryBatch=allCollisionQueries;
                const auto collisionStarted=std::chrono::steady_clock::now();
                std::vector<detail::BatchStateQuery> initialMeasurements;
                currentPhase="candidate_collision_batch";
                timingReporter.setPhase("collision_clearance_batch");
                try {
                    initialMeasurements=queryBatch.states(initialTasks,request.minimumClearance,stop,true,[&](std::size_t done,std::size_t total){
                        if(request.progress)emitProgress(nlohmann::json{{"type","collision_batch_progress"},{"done",done},{"total",total},
                            {"workers",queryBatch.workerCount()},{"scope",request.denseIntervalValidation?"dense_samples":"controls_or_coverage"}}.dump());
                    });
                } catch(const std::bad_function_call&) {
                    throw std::runtime_error("CPU IK collision callback failed: initial candidate batch");
                }
                currentPhase="candidate_batch_after_query";
                if(request.progress)emitProgress(nlohmann::json{{"type","operation_timing"},{"operation","collision_clearance_batch"},
                    {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-collisionStarted).count()},{"calls",initialTasks.size()}}.dump());
                if(request.progress)emitProgress(nlohmann::json{{"type","collision_batch_execution"},{"engine","cpu_bvh_openmp"},{"workers",queryBatch.lastWorkersUsed()},{"candidates",initialTasks.size()},{"small_batch_serial_threshold",8}}.dump());
                // The large coverage grid belongs only to points whose
                // original representative did not pass collision. Previously
                // the grid was built for every layer, including already safe
                // points, which multiplied the first round by the full 2200
                // point trajectory.
                // Fixed-path replay has one IK layer per dense sample, not per source control.
                std::vector<bool> initialPointPassed(ik.layers.size(),false);
                for(std::size_t li=0;li<ik.layers.size();++li) {
                    const auto& layer=ik.layers[li];
                    const auto& mapping=initialIndices[li];
                    for(const auto measurementIndex:mapping) {
                        if(measurementIndex==std::numeric_limits<std::size_t>::max()) {
                            initialPointPassed[layer.pointIndex]=true;
                            break;
                        }
                        if(measurementIndex<initialMeasurements.size() &&
                           initialMeasurements[measurementIndex].measured &&
                           initialMeasurements[measurementIndex].validation.valid) {
                            initialPointPassed[layer.pointIndex]=true;
                            break;
                        }
                    }
                }
                // Build the complete geometric coverage batch once for this
                // native evaluation.  The records stay native and carry their
                // source point index, so the subsequent GPU/CPU batch stages
                // can regroup results without Python exchanging seed arrays.
                detail::CoverageSeedBatch coverageBatch;
                struct CoverageAccepted {
                    std::vector<double> joints;
                    detail::SinglePointSeed seed;
                    double distance = std::numeric_limits<double>::quiet_NaN();
                    double penetration = std::numeric_limits<double>::quiet_NaN();
                    std::string rejection;
                    detail::CollisionPoseRank rank;
                };
                std::vector<std::vector<CoverageAccepted>> coverageAccepted(count);

                if(request.sparseCollisionOnly)result.diagnostics.push_back({"collision_pose_selection",
                    detail::collisionPoseSelectionDescription(request.minimumClearance,request.directPoseScoring).dump()});
                // Coverage is explicit. Dense interval verification disables
                // it above; CPU coverage uses the numerical solver below.
                const bool buildCoverageBatch=request.singlePointCoverage && spray;
                if(buildCoverageBatch) {
                    const int hostWorkerBudget=detail::collisionWorkerCount();
                    std::vector<std::unique_ptr<robotinstance::RobotInstance>> hostFkInstances;
                    hostFkInstances.reserve(hostWorkerBudget);
                    for(int lane=0;lane<hostWorkerBudget;++lane){
                        auto instance=std::make_unique<robotinstance::RobotInstance>(runtime->model,"coverage-host-fk");
                        instance->setBaseTransform(runtime->instance->getState().baseTransform);
                        instance->setJoints(runtime->instance->getState().q);
                        hostFkInstances.push_back(std::move(instance));
                    }
                    const auto privateHostFk=[&](std::size_t lane,const std::vector<double>& q){
                        auto& instance=*hostFkInstances.at(lane);
                        for(std::size_t j=0;j<dofs.size();++j)instance.setJoint(dofs[j],q.at(j));
                        ModelJointCoupling::update(instance);
                        const Eigen::Isometry3d pose=instance.getLinkTransform(request.tcpLinkName)*request.linkFromTcp;
                        if(!rigid(pose))throw std::runtime_error("Invalid private coverage TCP transform");
                        return pose;
                    };
                    double hostGenerationSeconds=0.;int hostGenerationWorkers=0;
                    coverageBatch.clear(count);
                    std::size_t coveragePointCount=0;
                    // Coverage submits one CUDA seed row per geometric pose. Capacity
                    // and memory accounting must use the actual row count.
                    const std::size_t coveragePosesPerSubmission=request.nativeGpuIk
                        ? gpuSeedCapacity : 262144u;
                    const auto hostBatchBudget=detail::nativeBatchHostBudgetBytes();
                    const std::size_t rowsPerGeometry=1u;
                    const auto estimatedHostBytesPerGeometry=rowsPerGeometry*detail::nativeBatchHostBytesPerSeed;
                    const auto geometricBatchCapacity=std::min(coveragePosesPerSubmission,hostBatchBudget/estimatedHostBytesPerGeometry);
                    if(!geometricBatchCapacity)throw std::runtime_error("No full candidate fits below 80% host-memory ceiling");
                    const auto processCoverageBatch=[&]() {
                        if(coverageBatch.records.empty())return;
                        const auto batchStarted=std::chrono::steady_clock::now();
                        if(stop())throw std::runtime_error("Coverage cancelled");
                    coverageBatch.finalize();
                    if(request.progress) {
                        const auto first=coverageBatch.records.front().pointIndex;
                        const bool singleCenter=std::all_of(coverageBatch.records.begin(),coverageBatch.records.end(),
                            [&](const auto& seed) { return seed.pointIndex==first; });
                        nlohmann::json center=nullptr;
                        if(singleCenter && !isTransition(first)) {
                            const auto& target=sprayTargets[first];
                            center={target.x(),target.y(),target.z()};
                        }
                        emitProgress(nlohmann::json{{"type","spray_search_center"},{"world_m",center}}.dump());
                    }
                    if(request.progress)emitProgress(nlohmann::json{{"type","coverage_seed_batch"},{"points",std::count_if(coverageBatch.offsets.begin()+1,coverageBatch.offsets.end(),[](auto n){return n>0;})},{"total_points",count},{"seeds",coverageBatch.records.size()},{"angle_step_deg",request.pointSearchAngleStepDeg},{"distance_step_mm",request.pointSearchDistanceStepMm},{"roll_step_deg",request.pointSearchRollStepDeg},{"roll_half_range_deg",request.pointSearchRollHalfRangeDeg}}.dump());

                    const auto hostPointPackStarted=std::chrono::steady_clock::now();
                    auto seedPoints=source.cartesianControlPoints.points;
                    seedPoints.clear();
                    seedPoints.reserve(coverageBatch.records.size());
                    for(std::size_t n=0;n<coverageBatch.records.size();++n) {
                        auto point=source.cartesianControlPoints.points[coverageBatch.records[n].pointIndex];
                        point.time=static_cast<double>(n);
                        point.tcpPose=coverageBatch.records[n].tcp;
                        seedPoints.push_back(point);
                    }
                    const double hostPointPackSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-hostPointPackStarted).count();
                    const auto seedIkStarted=std::chrono::steady_clock::now();
                    timingReporter.setPhase("global_ik");
                    // Coverage seeds are already the deterministic Cartesian
                    // search grid.  Do one warm-start IK solve per geometric
                    // seed; the legacy multi-root expansion belongs to the
                    // original/branch search and must not multiply this batch.
                    const int coverageIkAttemptsPerSeed = 1;
                    std::vector<std::vector<std::vector<double>>> seedRoots;
                    if(request.nativeGpuIk) {
                        seedRoots=gpuPoseRoots(seedPoints,ikOptions.model.seedJoints,ikOptions.maxIterations,0);
                    } else {
                        // CPU interval scans must use the real numerical IK
                        // chain.  gpuPoseRoots intentionally requires a
                        // deviceSeedSolver and used to invoke that empty
                        // std::function here, producing bad_function_call.
                        seedRoots.resize(seedPoints.size());
                        for(std::size_t n=0;n<seedPoints.size();++n) {
                            StoredMotionPlan one; one.robotId=source.robotId; one.jointNames=source.jointNames;
                            one.cartesianControlPoints.points.push_back(seedPoints[n]);
                            auto cpuOptions=ikOptions;
                            cpuOptions.deviceSeedSolver={};
                            cpuOptions.devicePoseCandidates.clear();
                            cpuOptions.cachedCandidates.clear();
                            cpuOptions.preferredJoints.clear();
                            cpuOptions.neighbourSeeds.clear();
                            cpuOptions.cachedCandidatesOnly=false;
                            cpuOptions.expandEveryPoint=false;
                            cpuOptions.planWholeTrajectoryTurns=false;
                            cpuOptions.acceptCandidate={};
                            cpuOptions.layerReady={};
                            cpuOptions.progress={};
                            cpuOptions.turnPlanningProgress={};
                            cpuOptions.seedCount=1;
                            const auto solved=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(one,cpuOptions);
                            if(!solved.layers.empty()) {
                                for(const auto& candidate:solved.layers.front().candidates)
                                    if(candidate.joints.size()==dimension) seedRoots[n].push_back(candidate.joints);
                            }
                        }
                    }
                    const double seedIkSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-seedIkStarted).count();
                    timingReporter.setPhase("global_fk_filtering");
                    std::vector<detail::BatchStateTask> seedTasks;
                    std::vector<std::size_t> seedTaskRecords;
                    // Keep an explicit rejection ledger for the geometric
                    // seed -> representative reduction.  Without this, the
                    // representative count alone cannot explain why most
                    // GPU rows did not reach collision testing.
                    std::size_t seedRowsWithoutRoot=0, seedRootDimensionRejects=0;
                    std::size_t seedPoseRejects=0, seedBranchRejects=0;
                    std::size_t seedFlangeRejects=0, seedStateRejects=0;
                    std::size_t seedRowsWithRepresentative=0;
                    const bool verifiedCoverageFanuc=verifiedFanucBranchModel(document,basePath,source.robotId,source.jointNames);
                    const auto hostFkStarted=std::chrono::steady_clock::now();
                    struct alignas(64) HostFkCounts {
                        std::size_t dimensionRejects=0,poseRejects=0,stateRejects=0,withoutRoot=0,evaluations=0;
                    };
                    std::vector<HostFkCounts> hostFkCounts(hostWorkerBudget);
                    const auto noRoot=std::numeric_limits<std::size_t>::max();
                    std::vector<std::size_t> selectedRoots(coverageBatch.records.size(),noRoot);
                    const int hostFkWorkers=detail::coverageHostParallelFor(coverageBatch.records.size(),hostWorkerBudget,
                        [&](std::size_t lane,std::size_t n){
                            if(stop())throw std::runtime_error("Coverage FK cancelled");
                            auto& stats=hostFkCounts[lane];bool sawRoot=false;
                            auto bestRootCost=std::make_tuple(1000,1000,std::numeric_limits<double>::infinity());
                            if(n<seedRoots.size())for(std::size_t r=0;r<seedRoots[n].size();++r){
                                const auto& q=seedRoots[n][r];
                                if(q.size()!=dimension){++stats.dimensionRejects;continue;}
                                sawRoot=true;++stats.evaluations;
                                const auto actual=privateHostFk(lane,q);
                                const auto& target=coverageBatch.records[n].tcp;
                                if(!actual.matrix().allFinite() ||
                                   (actual.translation()-target.translation()).norm()>request.maximumTcpPositionDeviation ||
                                   Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()))>request.maximumTcpOrientationDeviation){
                                    ++stats.poseRejects;continue;
                                }
                                const auto index=coverageBatch.records[n].pointIndex;
                                if(isTransition(index) && !inTransitionBounds(index,actual.translation())){
                                    ++stats.stateRejects;continue;
                                }
                                if(isTransition(index) && request.transitionReferenceRotations.size()==count &&
                                   Eigen::Quaterniond(worldFromFrame.linear()*request.transitionReferenceRotations[index].toRotationMatrix()).angularDistance(
                                       Eigen::Quaterniond(actual.linear()))>request.transitionSearchMaxAngleDeg*3.14159265358979323846/180+1e-10){
                                    ++stats.stateRejects;continue;
                                }
                                int mismatch=0;
                                if(verifiedCoverageFanuc && !request.collisionPreferredConfiguration.empty()){
                                    std::string key;try{key=m710ControllerConfiguration(q).substr(0,5);}catch(...){}
                                    mismatch=key.empty()?100:0;
                                    if(!key.empty())for(std::size_t k=0;k<std::max(key.size(),request.collisionPreferredConfiguration.size());++k)
                                        if(k>=key.size() || k>=request.collisionPreferredConfiguration.size() || key[k]!=request.collisionPreferredConfiguration[k])++mismatch;
                                }
                                const double pError=(actual.translation()-target.translation()).norm();
                                const double rError=Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()));
                                const int precision=pError<=ikOptions.positionTolerance && rError<=ikOptions.orientationTolerance?0:
                                    pError<=.002 && rError<=.002?1:2;
                                const auto& reference=request.collisionConfigurationReferenceJoints.empty()?ikOptions.model.seedJoints:request.collisionConfigurationReferenceJoints;
                                double distance=0.;for(std::size_t k=0;k<q.size() && k<reference.size();++k)distance+=(q[k]-reference[k])*(q[k]-reference[k]);
                                const auto cost=std::make_tuple(mismatch,precision,distance);
                                if(selectedRoots[n]==noRoot || cost<bestRootCost || (cost==bestRootCost && q<seedRoots[n][selectedRoots[n]])){
                                    selectedRoots[n]=r;bestRootCost=cost;
                                }
                            }
                            if(!sawRoot)++stats.withoutRoot;
                        });
                    std::size_t hostFkEvaluations=0;
                    for(const auto& stats:hostFkCounts){
                        seedRootDimensionRejects+=stats.dimensionRejects;seedPoseRejects+=stats.poseRejects;
                        seedStateRejects+=stats.stateRejects;seedRowsWithoutRoot+=stats.withoutRoot;
                        hostFkEvaluations+=stats.evaluations;
                    }
                    fkMisses+=hostFkEvaluations;
                    seedRowsWithRepresentative=static_cast<std::size_t>(std::count_if(selectedRoots.begin(),selectedRoots.end(),[&](auto r){return r!=noRoot;}));
                    seedTasks.reserve(seedRowsWithRepresentative);seedTaskRecords.reserve(seedRowsWithRepresentative);
                    // Deterministic compaction: preserve the original geometric/root order.
                    for(std::size_t n=0;n<selectedRoots.size();++n)if(selectedRoots[n]!=noRoot){
                        seedTasks.push_back({std::move(seedRoots[n][selectedRoots[n]]),false,{}});seedTaskRecords.push_back(n);
                    }
                    const double hostFkSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-hostFkStarted).count();
                    const auto hostProfile=nlohmann::json{{"type","host_coverage_profile"},{"engine","openmp_private_robot_fk"},
                        {"worker_budget",hostWorkerBudget},{"generation_workers",hostGenerationWorkers},{"fk_workers",hostFkWorkers},
                        {"generation_seconds",hostGenerationSeconds},{"point_pack_seconds",hostPointPackSeconds},
                        {"fk_filter_compact_seconds",hostFkSeconds},{"fk_evaluations",hostFkEvaluations},
                        {"seed_count",coverageBatch.records.size()}};
                    if(request.progress)emitProgress(hostProfile.dump());
                    result.diagnostics.push_back({"host_coverage_profile",hostProfile.dump()});
                    if(request.progress)emitProgress(nlohmann::json{{"type","coverage_batch_execution"},{"phase","global_ik"},{"seed_count",coverageBatch.records.size()},{"ik_attempts_per_seed",coverageIkAttemptsPerSeed},{"ik_attempts_total",coverageBatch.records.size()*coverageIkAttemptsPerSeed},{"gpu_seed_capacity",gpuSeedCapacity},{"geometric_batch_capacity",geometricBatchCapacity},{"host_memory_ceiling_percent",80},{"host_batch_budget_bytes",hostBatchBudget},{"estimated_host_bytes_per_candidate",estimatedHostBytesPerGeometry},{"ik_input_rows",seedRoots.size()},{"ik_rows_without_root",seedRowsWithoutRoot},{"ik_root_dimension_rejects",seedRootDimensionRejects},{"pose_rejects",seedPoseRejects},{"branch_rejects",seedBranchRejects},{"flange_rejects",seedFlangeRejects},{"state_rejects",seedStateRejects},{"ik_representatives",seedRowsWithRepresentative},{"collision_queries",0},{"passed_seeds",0},{"passed_points",0},{"engine","cuda_ik"}}.dump());
                    timingReporter.setPhase("global_collision");
                    const auto seedCollisionStarted=std::chrono::steady_clock::now();
                    const auto seedMeasurements=queryBatch.states(seedTasks,request.minimumClearance,stop,true,[&](std::size_t done,std::size_t total){
                        if(request.progress)emitProgress(nlohmann::json{{"type","collision_batch_progress"},{"done",done},{"total",total},
                            {"workers",queryBatch.workerCount()},{"scope","coverage"}}.dump());
                    });
                    const double seedCollisionSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-seedCollisionStarted).count();
                    std::size_t passedSeedCount=0,clearanceBandRejected=0;
                    std::map<std::string,std::size_t> seedCollisionRejects;
                    for(std::size_t k=0;k<seedMeasurements.size();++k) {
                        if(!seedMeasurements[k].measured) { ++seedCollisionRejects["not_measured"]; continue; }
                        const auto& validation=seedMeasurements[k].validation;
                        const bool fallback=request.retainClearanceFallback && detail::clearanceOnlyRejection(validation.diagnosticCode,seedMeasurements[k].nearest.distanceMeters);
                        if(!validation.valid) {
                            ++seedCollisionRejects[validation.diagnosticCode.empty()?"unknown":validation.diagnosticCode];
                            if(!fallback)continue;
                        }
                        const auto recordIndex=seedTaskRecords[k];
                        const auto& record=coverageBatch.records[recordIndex];
                        const auto& nearest=seedMeasurements[k].nearest;
                        if(fallback && request.clearanceFallbackFloor && nearest.distanceMeters<*request.clearanceFallbackFloor)continue;
                        if(!nearest.valid || !std::isfinite(nearest.distanceMeters) ||
                           (request.minimumClearanceEnabled && nearest.distanceMeters<=request.minimumClearance && !fallback))continue;
                        if(!fallback)++passedSeedCount;
                        if(!request.pointSearchMaximumClearances.empty() &&
                           nearest.distanceMeters>request.pointSearchMaximumClearances[record.pointIndex]){++clearanceBandRejected;continue;}
                        auto& accepted=coverageAccepted[record.pointIndex];
                        CoverageAccepted candidate{seedTasks[k].joints,record.seed,nearest.valid?nearest.distanceMeters:std::numeric_limits<double>::quiet_NaN(),seedMeasurements[k].penetration, fallback?validation.diagnosticCode:std::string()};
                        if(!request.sparseCollisionOnly)accepted.push_back(std::move(candidate));
                        else {
                            const auto actual=fk(candidate.joints);
                            const auto& reference=request.coverageRankingPosesWorld.empty()?
                                source.cartesianControlPoints.points[record.pointIndex].tcpPose:request.coverageRankingPosesWorld.at(record.pointIndex);
                            const auto rank=detail::collisionPoseRank(!fallback,candidate.distance,request.minimumClearance,
                                (actual.translation()-reference.translation()).norm(),
                                Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(reference.linear())),
                                std::abs(record.seed.distance-(request.pointSearchOriginalDistances.empty()?request.sprayDistances[record.pointIndex]:request.pointSearchOriginalDistances[record.pointIndex])),request.directPoseScoring);
                            candidate.rank=rank;
                            if(!rank.valid)continue;
                            if(!fallback)accepted.push_back(std::move(candidate));
                            else if(accepted.empty())accepted.push_back(std::move(candidate));
                            else if(!accepted.front().rejection.empty() && (request.clearanceFallbackFloor
                                ? rank.clearance>accepted.front().rank.clearance
                                : detail::betterCollisionPose(rank,accepted.front().rank)))
                                accepted.front()=std::move(candidate);
                        }
                    }
                    if(clearanceBandRejected)result.diagnostics.push_back({"clearance_band_selection",
                        nlohmann::json{{"safe_seeds",passedSeedCount},{"omitted_from_selection",clearanceBandRejected}}.dump()});
                    std::size_t passedPointCount=0;
                    for(const auto& values:coverageAccepted)if(std::any_of(values.begin(),values.end(),[](const auto& v){return v.rejection.empty();}))++passedPointCount;
                    if(request.progress)emitProgress(nlohmann::json{{"type","coverage_batch_execution"},{"seed_count",coverageBatch.records.size()},{"ik_attempts_per_seed",coverageIkAttemptsPerSeed},{"ik_attempts_total",coverageBatch.records.size()*coverageIkAttemptsPerSeed},{"gpu_seed_capacity",gpuSeedCapacity},{"geometric_batch_capacity",geometricBatchCapacity},{"host_memory_ceiling_percent",80},{"host_batch_budget_bytes",hostBatchBudget},{"estimated_host_bytes_per_candidate",estimatedHostBytesPerGeometry},{"ik_input_rows",seedRoots.size()},{"ik_rows_without_root",seedRowsWithoutRoot},{"ik_root_dimension_rejects",seedRootDimensionRejects},{"pose_rejects",seedPoseRejects},{"branch_rejects",seedBranchRejects},{"flange_rejects",seedFlangeRejects},{"state_rejects",seedStateRejects},{"ik_representatives",seedRowsWithRepresentative},{"collision_queries",seedTasks.size()},{"openmp_workers",queryBatch.lastWorkersUsed()},{"collision_rejects",seedCollisionRejects},{"passed_seeds",passedSeedCount},{"passed_points",passedPointCount},{"ik_seconds",seedIkSeconds},{"collision_seconds",seedCollisionSeconds},{"host_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-batchStarted).count()-seedIkSeconds-seedCollisionSeconds},{"total_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-batchStarted).count()},{"minimum_clearance_enabled",request.minimumClearanceEnabled},{"minimum_clearance_m",request.minimumClearance},{"engine","cuda_ik_plus_cpu_bvh_openmp"}}.dump());

                    };
                    std::vector<detail::CoverageHostGrid> grids;
                    std::size_t totalGeometricCandidates=0;
                    timingReporter.setPhase("global_seed_planning");
                    for(const auto& seedLayer:ik.layers) {
                        const auto pointIndex=seedLayer.pointIndex;
                        // Single-point collision optimization covers every
                        // pending collision point.  Transition points used to
                        // be skipped here, which made the final batches show
                        // zero geometric seeds when only point_type=2 points
                        // remained.  They still have a source spray target
                        // and can use the same deterministic ray/distance/
                        // roll grid; later path semantics decide whether the
                        // target is a fixed process obligation.
                        if(pointIndex>=count)continue;
                        if(initialPointPassed[pointIndex] && !request.collisionEndpointCoverageOnly)continue;
                        ++coveragePointCount;
                        const auto& initial=source.cartesianControlPoints.points[pointIndex].tcpPose;
                        const Eigen::Vector3d v0=detail::sphericalSearchAxis(initial.linear(),request.sprayAxis);
                        Eigen::Vector3d e1=initial.linear().col(0)-initial.linear().col(0).dot(v0)*v0;
                        if(e1.norm()<1e-9)e1=initial.linear().col(1)-initial.linear().col(1).dot(v0)*v0;
                        if(e1.norm()<1e-9) {
                            const Eigen::Vector3d fallback=std::abs(v0.dot(Eigen::Vector3d::UnitX()))<.9?Eigen::Vector3d::UnitX():Eigen::Vector3d::UnitY();
                            e1=fallback-fallback.dot(v0)*v0;
                        }
                        e1.normalize();
                        const Eigen::Vector3d e2=v0.cross(e1).normalized();
                        const double d0=detail::sphericalSearchDistance(request.sprayDistances[pointIndex]);
                        const double lo=request.pointSearchMinDistances.empty()?d0:request.pointSearchMinDistances[pointIndex];
                        const double hi=request.pointSearchMaxDistances.empty()?d0:request.pointSearchMaxDistances[pointIndex];

                        detail::IndexedSinglePointSeedGrid grid(v0,e1,e2,request.pointSearchMaxAngleDeg,
                            request.pointSearchAngleStepDeg,d0,lo,hi,request.pointSearchDistanceStepMm,
                            request.pointSearchRollStepDeg,request.pointSearchRollHalfRangeDeg);
                        if(grid.size()>std::numeric_limits<std::size_t>::max()-totalGeometricCandidates)
                            throw std::runtime_error("Native complete candidate count overflow");
                        totalGeometricCandidates+=grid.size();
                        grids.push_back({pointIndex,std::move(grid),Eigen::Quaterniond(initial.linear())});
                    }
                    if(request.progress)emitProgress(nlohmann::json{{"type","coverage_batch_plan"},
                        {"geometric_candidates",totalGeometricCandidates},{"gpu_seed_rows",totalGeometricCandidates*rowsPerGeometry},
                        {"geometric_batch_capacity",geometricBatchCapacity},{"gpu_seed_capacity",gpuSeedCapacity},
                        {"host_memory_ceiling_percent",80},{"host_batch_budget_bytes",hostBatchBudget},
                        {"estimated_host_bytes_per_candidate",estimatedHostBytesPerGeometry},
                        {"planned_batches",totalGeometricCandidates/geometricBatchCapacity+(totalGeometricCandidates%geometricBatchCapacity!=0)},
                        {"generation_policy","complete_indexed_native_batch"}}.dump());
                    const auto finalizeQualifiedPool=[&](std::size_t point) {
                        auto& accepted=coverageAccepted[point];
                        detail::QualifiedMovementRange tcpRange;
                        for(const auto& candidate:accepted)tcpRange.include(candidate.rank);
                        for(auto& candidate:accepted)detail::scoreQualifiedPose(candidate.rank,tcpRange);
                        std::stable_sort(accepted.begin(),accepted.end(),[](const auto& a,const auto& b){
                            return detail::betterCollisionPose(a.rank,b.rank);
                        });
                        std::vector<CoverageAccepted> retained;
                        for(auto& candidate:accepted) {
                            if(!candidate.rank.qualified && !retained.empty())break;
                            const bool duplicate=std::any_of(retained.begin(),retained.end(),[&](const auto& old){
                                return (old.seed.direction-candidate.seed.direction).norm()<1e-9 &&
                                    std::abs(old.seed.distance-candidate.seed.distance)<1e-9 &&
                                    std::abs(old.seed.roll-candidate.seed.roll)<1e-9;
                            });
                            if(!duplicate)retained.push_back(std::move(candidate));
                            if(retained.size()>=request.retainedSafePoseCount)break;
                        }
                        accepted=std::move(retained);
                    };
                    std::size_t nextGrid=0,finishedGeometry=0;
                    for(std::size_t begin=0;begin<totalGeometricCandidates;) {
                        const auto batchCount=std::min(geometricBatchCapacity,totalGeometricCandidates-begin);
                        coverageBatch.clear(count);coverageBatch.records.reserve(batchCount);
                        timingReporter.setPhase("global_seed_generation");
                        // Fully materialize the planned batch before either CUDA
                        // or BVH runs. Index ranges cover the full grid exactly once.
                        const auto hostGenerationStarted=std::chrono::steady_clock::now();
                        hostGenerationWorkers=detail::materializeCoverageHostBatch(grids,sprayTargets,request.sprayAxis,
                            begin,batchCount,coverageBatch,hostWorkerBudget,stop);
                        hostGenerationSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-hostGenerationStarted).count();
                        processCoverageBatch();begin+=batchCount;
                        // A point can span native batches. Normalize once its complete grid has been evaluated.
                        while(request.sparseCollisionOnly && nextGrid<grids.size() &&
                              grids[nextGrid].seeds.size()<=begin-finishedGeometry) {
                            finishedGeometry+=grids[nextGrid].seeds.size();
                            finalizeQualifiedPool(grids[nextGrid++].point);
                        }
                    }



                }
                timingReporter.setPhase("post_collision_point_validation");
                selectedPredecessors.clear();
                std::size_t layerOrdinal=0;
                for(auto& layer:ik.layers) {
                    const auto freshBefore=freshCandidates;
                    std::vector<std::string> reasons;
                    std::vector<double> distances,penetrations;
                    std::size_t candidateOrdinal=0;
                    for(const auto& candidate:layer.candidates) {
                        const auto measurementIndex=initialIndices.at(layerOrdinal).at(candidateOrdinal++);
                        if(stop()){if(cacheEnabled)cache->passed.clear();return fail("cancelled","Candidate checks cancelled.");}
                        const auto key=cacheEnabled?cacheKey(candidate.joints):std::string();
                        if(cacheEnabled) {
                            const auto hit=cache->passed.find(key);
                            if(hit!=cache->passed.end()) {
                                const auto cachedReason=continuityReason(layer.pointIndex,candidate.joints);
                                reasons.push_back(cachedReason);distances.push_back(hit->second.distance);penetrations.push_back(hit->second.penetration);
                                if(cachedReason.empty() && layer.pointIndex < result.safeCandidateCounts.size())
                                    ++result.safeCandidateCounts[layer.pointIndex];
                                ++reusedCandidates;continue;
                            }
                        }
                        stateFailure.clear();
                        const PointCheck* checked=nullptr;
                        if(streamingPoints) {
                            const auto found=pointChecks.at(layer.pointIndex).find(candidate.joints);
                            if(found!=pointChecks.at(layer.pointIndex).end())checked=&found->second;
                        }
                        const auto& measured=initialMeasurements.at(measurementIndex);
                        const bool kinematicValid=checked?checked->valid:stateValid(candidate.joints,true,&measured);
                        const bool coneValid=flangeInSafetyCone(layer.pointIndex,candidate.joints);
                        const bool valid=kinematicValid && coneValid;
                        if(checked)stateFailure=checked->reason;
                        if(kinematicValid && !coneValid)stateFailure="flange_safety_cone";
                        reasons.push_back(valid?continuityReason(layer.pointIndex,candidate.joints):stateFailure);
                        if(valid && reasons.back().empty() && layer.pointIndex < result.safeCandidateCounts.size())
                            ++result.safeCandidateCounts[layer.pointIndex];
                        if(valid && reasons.back().empty() && candidate.tcpPoseValid) {
                            Eigen::Isometry3d candidatePose=Eigen::Isometry3d::Identity();
                            candidatePose.matrix()=Eigen::Map<const Eigen::Matrix4d>(candidate.tcpPoseMatrix.data());
                            recordSafeCandidateParameters(layer.pointIndex,source.cartesianControlPoints.points[layer.pointIndex].tcpPose,
                                candidatePose,layer.pointIndex<request.sprayDistances.size()?request.sprayDistances[layer.pointIndex]:0.0,
                                measured.nearest.valid?measured.nearest.distanceMeters:std::numeric_limits<double>::quiet_NaN());
                        }
                        const auto nearest=measured.nearest;
                        distances.push_back((stateFailure=="virtual_baffle_clearance_violation" || !isVirtualBaffleFailure(stateFailure)) && nearest.valid?nearest.distanceMeters:std::numeric_limits<double>::quiet_NaN());
                        penetrations.push_back(isVirtualBaffleFailure(stateFailure)?std::numeric_limits<double>::quiet_NaN():measured.penetration);
                        ++freshCandidates;
                        if(cacheEnabled && valid) {
                            if(cache->passed.size()>=200000)cache->passed.clear();
                            cache->passed[key]={distances.back(),penetrations.back()};
                        }
                    }
                    ++layerOrdinal;
                    const auto initialCandidateChecks=freshCandidates-freshBefore;
                    const bool originalInitialFailed=std::all_of(reasons.begin(),reasons.end(),[](const auto& r){return !r.empty();});
                    if(request.singlePointCoverage && layer.pointIndex<coverageAccepted.size()) {
                        for(const auto& accepted:coverageAccepted[layer.pointIndex]) {
                            CartesianIkCandidate candidate;candidate.joints=accepted.joints;
                            candidate.sampledSprayDistanceM=accepted.seed.distance;
                            const auto actual=fk(candidate.joints);
                            candidate.tcpPoseMatrix=nativeTcpPoseMatrix(actual);
                            candidate.tcpPoseValid=actual.matrix().allFinite();
                            layer.candidates.push_back(candidate);
                            reasons.push_back(accepted.rejection);distances.push_back(accepted.distance);penetrations.push_back(accepted.penetration);
                            if(accepted.rejection.empty() && layer.pointIndex < result.safeCandidateCounts.size())
                                ++result.safeCandidateCounts[layer.pointIndex];
                        }
                    }
                    nlohmann::json initialFeedback=nlohmann::json::array();
                    for(std::size_t c=0;c<reasons.size();++c)initialFeedback.push_back({{"q_rad",layer.candidates[c].joints},{"valid",reasons[c].empty()},{"rejection",reasons[c]}});
                    const int pointAttemptsUncapped=request.pointSearchAttemptLimits.empty()?request.pointSearchAttempts:std::min(request.pointSearchAttempts,request.pointSearchAttemptLimits[layer.pointIndex]);
                    const int pointAttempts=request.singlePointCoverage?
                        std::min(pointAttemptsUncapped,1+request.pointSearchEvolutionRounds):
                        std::min(pointAttemptsUncapped,request.pointSearchOuterRound<=4?(request.pointSearchRefineFeasible?4:8):request.pointSearchOuterRound<=10?64:128);
                    const bool predecessorReady=!hardPointContinuity || request.pointSearchSourceIndices[layer.pointIndex]==0 || predecessor(layer.pointIndex).size()==6;
                    // A point with an initially valid representative is done
                    // for the collision stage. Deterministic spherical seed
                    // evolution is reserved for points whose first physical
                    // candidate failed; this prevents already-clear points
                    // from being re-searched through all 8 evolution rounds.
                    const bool initialFailed=originalInitialFailed;
                    // Single-point coverage is completed by the one global
                    // spherical seed batch above. Do not fall through into
                    // the legacy per-point GA/evolution loop: that would
                    // re-test the same point up to 8 iterations and report
                    // "trial budget" despite the deterministic batch having
                    // already produced its representative candidates. Points
                    // without an accepted seed remain unresolved and are
                    // regenerated in the next outer coverage round.
                    if(!request.singlePointCoverage && pointAttempts>0 && predecessorReady && !stop() &&
                        (request.pointSearchRefineFeasible || initialFailed)) {
                        bool hadCollision=std::any_of(reasons.begin(),reasons.end(),[](const auto& r){return r=="state_in_collision" || isVirtualBaffleFailure(r);});
                        const auto started=std::chrono::steady_clock::now();
                        const auto expired=[&](){return request.pointSearchSeconds>0 && std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>=request.pointSearchSeconds;};
                        const bool transition=isTransition(layer.pointIndex);
                        const bool fixedSpray=spray && !transition;
                        if(request.progress) {
                            nlohmann::json center=nullptr;
                            if(fixedSpray) {
                                const auto& target=sprayTargets[layer.pointIndex];
                                center={target.x(),target.y(),target.z()};
                            }
                            emitProgress(nlohmann::json{{"type","spray_search_center"},{"world_m",center}}.dump());
                        }
                        const bool singleCoverage=request.singlePointCoverage && fixedSpray;
                        const bool collisionGenetic=(request.collisionGenetic3600 || singleCoverage) && request.nativeGpuIk && !request.pointSearchRefineFeasible && (fixedSpray || transition) && (singleCoverage || request.pointSearchOuterRound>=4);
                        CollisionGeneticPopulation genetic(unsigned(104729*request.pointSearchSequence+7919*layer.pointIndex+17),transition,transitionBox);
                        int evolutionCompleted=0,explorationCompleted=0;
                        double firstFeasibleMs=-1.;int firstFeasibleBatch=-1;
                        bool evolutionBudgetReached=false;
                        const double maxAngle=transition?request.transitionSearchMaxAngleDeg:request.pointSearchMaxAngleDeg;
                        const auto center=transitionCenters[layer.pointIndex];
                        const auto initial=source.cartesianControlPoints.points[layer.pointIndex].tcpPose;
                        Eigen::Vector3d bestPosition=initial.translation();
                        const Eigen::Quaterniond initialRotation(initial.linear());
                        const auto reference=initialRotation*(request.pointSearchReferenceDelta.empty()?Eigen::Quaterniond::Identity():request.pointSearchReferenceDelta[layer.pointIndex]);
                        Eigen::Quaterniond bestRotation=initialRotation;
                        double bestSprayDistance=spray?request.sprayDistances[layer.pointIndex]:0;
                        if(singleCoverage)bestSprayDistance=detail::sphericalSearchDistance(bestSprayDistance);
                        const double lowerDistance=distanceSearch?request.pointSearchMinDistances[layer.pointIndex]:bestSprayDistance;
                        const double upperDistance=distanceSearch?request.pointSearchMaxDistances[layer.pointIndex]:bestSprayDistance;
                        std::vector<detail::SinglePointSeed> sphericalSeeds;
                        // The global coverage batch already performed the
                        // first seed IK/collision pass. Start this point's
                        // evolution from that measured parent set instead of
                        // replaying geometric exploration locally.
                        const bool coverageSeedBatchReady=request.singlePointCoverage &&
                            layer.pointIndex<coverageAccepted.size() && !coverageAccepted[layer.pointIndex].empty();
                        if(singleCoverage) {
                            const Eigen::Vector3d v0=detail::sphericalSearchAxis(initial.linear(),request.sprayAxis);
                            Eigen::Vector3d e1=initial.linear().col(0)-initial.linear().col(0).dot(v0)*v0;
                            if(e1.norm()<1e-9)e1=initial.linear().col(1)-initial.linear().col(1).dot(v0)*v0;
                            if(e1.norm()<1e-9) {
                                const Eigen::Vector3d fallback=std::abs(v0.dot(Eigen::Vector3d::UnitX()))<.9?Eigen::Vector3d::UnitX():Eigen::Vector3d::UnitY();
                                e1=fallback-fallback.dot(v0)*v0;
                            }
                            e1.normalize();
                            const Eigen::Vector3d e2=v0.cross(e1).normalized();
                            if(buildCoverageBatch) {
                                const auto range=coverageBatch.range(layer.pointIndex);
                                sphericalSeeds.reserve(range.second-range.first);
                                for(std::size_t n=range.first;n<range.second;++n)sphericalSeeds.push_back(coverageBatch.records[n].seed);
                            } else sphericalSeeds=detail::generateSinglePointSeeds(v0,e1,e2,maxAngle,request.pointSearchAngleStepDeg,
                                bestSprayDistance,lowerDistance,upperDistance,request.pointSearchDistanceStepMm,request.pointSearchRollStepDeg,request.pointSearchRollHalfRangeDeg);
                            if(sphericalSeeds.empty())continue;
                        }
                        if(coverageSeedBatchReady) {
                            explorationCompleted=1;
                            sphericalSeeds.clear();
                        }
                        std::vector<double> warm=layer.candidates.empty()?ikOptions.model.seedJoints:layer.candidates.front().joints;
                        const bool sourceObjective=true;
                        const double sourceDistance=request.pointSearchOriginalDistances.empty()?bestSprayDistance:request.pointSearchOriginalDistances[layer.pointIndex];
                        const Eigen::Vector3d preferenceOrigin=fixedSpray?
                            (sprayTargets[layer.pointIndex]-sourceDistance*reference.toRotationMatrix()*request.sprayAxis).eval():center;
                        const auto preference=[&](const Eigen::Quaterniond& rotation,double distance,const Eigen::Vector3d& position) {
                            return posePreference(preferenceOrigin,reference,sourceDistance,position,rotation,distance);
                        };
                        constexpr double scorePi=3.14159265358979323846;
                        const auto scorePrevious=predecessor(layer.pointIndex);
                        const auto scoreNext=request.pointSearchNextJoints.empty()?std::vector<double>{}:request.pointSearchNextJoints[layer.pointIndex];
                        const auto objective=[&](const Eigen::Quaterniond& rotation,double distance,const Eigen::Vector3d& position,const std::vector<double>& q=std::vector<double>{}) {
                            const auto value=preference(rotation,distance,position);
                            if(!collisionGenetic)return std::get<0>(value)+1e-6*std::get<1>(value)+1e-12*std::get<2>(value);
                            const auto edge=[&](const std::vector<double>& neighbor) {
                                double v=0.;for(std::size_t j=0;j<q.size();++j)v=std::max(v,std::abs(q[j]-neighbor[j]));return v/(scorePi/2);
                            };
                            std::vector<double> sides;
                            if(!q.empty() && scorePrevious.size()==q.size())sides.push_back(edge(scorePrevious));
                            if(!q.empty() && scoreNext.size()==q.size())sides.push_back(edge(scoreNext));
                            double continuous=0.;if(!sides.empty()) {
                                double sum=0.;for(double v:sides)sum+=v;
                                continuous=.75*(*std::max_element(sides.begin(),sides.end()))+.25*sum/sides.size();
                            }
                            const double d0=std::max(1e-9,std::abs(sourceDistance));
                            const double positionScale=transition?(request.transitionPositionUnbounded?transitionReach:transitionBox?request.transitionAxisRanges.norm():request.transitionSearchRadius):2.8*d0;
                            const double sprayPenalty=fixedSpray?std::get<1>(value)/(.8*d0):0.;
                            const double positionPenalty=std::get<0>(value)/std::max(1e-9,positionScale);
                            return .40*continuous+.30*sprayPenalty+.15*positionPenalty+.15*std::get<2>(value)/scorePi;
                        };
                        double bestObjective=objective(initialRotation,bestSprayDistance,bestPosition,warm);
                        const double initialObjective=bestObjective;
                        double bestScore=-2, bestDistance=std::numeric_limits<double>::quiet_NaN(),bestDepth=std::numeric_limits<double>::quiet_NaN();
                        for(std::size_t c=0;c<reasons.size();++c) {
                            const double initialCost=objective(initialRotation,bestSprayDistance,bestPosition,layer.candidates[c].joints);
                            const double score=sourceObjective && reasons[c].empty()?2+1/(1+initialCost):pointSearchRank(reasons[c].empty(),reasons[c],distances[c]);
                            if(score>bestScore || (score==bestScore && std::isfinite(penetrations[c]) && (!std::isfinite(bestDepth) || penetrations[c]<bestDepth))){bestScore=score;bestDepth=penetrations[c];bestDistance=distances[c];warm=layer.candidates[c].joints;}
                        }
                        if(singleCoverage && bestScore>=2) {
                            TransitionSearchPopulation::X sourceSeed=TransitionSearchPopulation::X::Zero();
                            sourceSeed[2]=-1.;
                            sourceSeed[3]=upperDistance>lowerDistance?2.*(bestSprayDistance-lowerDistance)/(upperDistance-lowerDistance)-1.:0.;
                            genetic.accepted(sourceSeed,bestObjective);
                            if(coverageSeedBatchReady) {
                                const double angle=std::max(1e-12,maxAngle*scorePi/180.0);
                                for(const auto& accepted:coverageAccepted[layer.pointIndex]) {
                                    TransitionSearchPopulation::X parent=TransitionSearchPopulation::X::Zero();
                                    parent[0]=std::clamp(accepted.seed.theta/angle,0.,1.);
                                    parent[1]=std::fmod(accepted.seed.phi/(2.*scorePi)+1.,1.);
                                    parent[2]=std::clamp(accepted.seed.roll/scorePi-1.,-1.,1.);
                                    parent[3]=upperDistance>lowerDistance?2.*(accepted.seed.distance-lowerDistance)/(upperDistance-lowerDistance)-1.:0.;
                                    genetic.accepted(parent,objective(initialRotation,accepted.seed.distance,bestPosition,warm));
                                }
                            }
                        }
                        if(hardPointContinuity && !std::any_of(reasons.begin(),reasons.end(),[](const auto& reason){return reason.empty();})) {
                            const auto previous=predecessor(layer.pointIndex);
                            if(previous.size()==6)warm=previous;
                        }
                        if(collisionGenetic) {
                            bestObjective=objective(initialRotation,bestSprayDistance,bestPosition,warm);
                            for(std::size_t k=0;k<layer.candidates.size();++k)if(reasons[k].empty() && layer.candidates[k].joints==warm) {
                                if(k){std::swap(layer.candidates[0],layer.candidates[k]);std::swap(reasons[0],reasons[k]);std::swap(distances[0],distances[k]);std::swap(penetrations[0],penetrations[k]);}break;
                            }
                        }
                        int attempts=0,ikTrials=0,collisionQueries=0;bool solved=bestScore>=2;
                        // Preview telemetry follows the search clock, not the
                        // acceptance clock. Rejected trials still provide a
                        // measured joint pose for the live diagnostic view.
                        auto lastSearchPreview=std::chrono::steady_clock::now()-std::chrono::milliseconds(100);
                        std::map<std::string,TransitionSearchPopulation::Fitness> visited;
                        nlohmann::json history=nlohmann::json::array();
                        const auto rememberTrial=[&](nlohmann::json trial) {
                            history.push_back(std::move(trial));
                            if(history.size()<=512)return;
                            // Keep the best measured feasible alternatives and recent
                            // diagnostics. Primary best state and counters are separate.
                            auto retained=history.get<std::vector<nlohmann::json>>();
                            std::stable_sort(retained.begin(),retained.end(),[](const auto& a,const auto& b) {
                                const bool av=a.value("valid",false),bv=b.value("valid",false);
                                if(av!=bv)return av;
                                return a.value("objective_cost",std::numeric_limits<double>::infinity())<b.value("objective_cost",std::numeric_limits<double>::infinity());
                            });
                            nlohmann::json compact=nlohmann::json::array();
                            for(std::size_t k=0;k<128;++k)compact.push_back(std::move(retained[k]));
                            for(std::size_t k=history.size()-128;k<history.size();++k)compact.push_back(std::move(history[k]));
                            history=std::move(compact);
                        };

                        const double pi=std::acos(-1.0);
                        const double angleLimit=maxAngle*pi/180;
                        const Eigen::AngleAxisd initialDelta(reference.conjugate()*initialRotation);
                        TransitionSearchPopulation::X seed=TransitionSearchPopulation::X::Zero();
                        seed.head<3>()=initialDelta.axis()*initialDelta.angle()/angleLimit;
                        seed[3]=upperDistance>lowerDistance?2*(bestSprayDistance-lowerDistance)/(upperDistance-lowerDistance)-1:0;
                        const Eigen::Vector3d transitionScale=request.transitionPositionUnbounded?Eigen::Vector3d::Constant(transitionReach):(transitionBox?request.transitionAxisRanges:Eigen::Vector3d::Constant(request.transitionSearchRadius));
                        const Eigen::Matrix3d transitionFrame=transitionBasis(layer.pointIndex);
                        const auto normalizedPosition=[&](const Eigen::Vector3d& position) {
                            Eigen::Vector3d value=transitionFrame.transpose()*(position-center);
                            for(int j=0;j<3;++j)value[j]=transitionScale[j]>0?value[j]/transitionScale[j]:0;
                            return value;
                        };
                        if(transition)seed.tail<3>()=normalizedPosition(bestPosition);
                        const unsigned randomSeed=unsigned(104729*request.pointSearchSequence+7919*layer.pointIndex+17);
                        const bool directedEvolution=request.nativeGpuIk || request.pointSearchRefineFeasible;
                        const int populationSize=directedEvolution?16:request.pointSearchBatchSize;
                        TransitionSearchPopulation ga(randomSeed,seed,populationSize,true,transitionBox),de(randomSeed+1,seed,populationSize,true,transitionBox),cma(randomSeed+2,seed,populationSize,true,transitionBox);
                        auto goal=TransitionSearchPopulation::X::Zero().eval();
                        goal[3]=upperDistance>lowerDistance?2*(sourceDistance-lowerDistance)/(upperDistance-lowerDistance)-1:0;
                        PointSearchRrt<7> rrt(randomSeed+3,goal);
                        if(directedEvolution)rrt.refinementArchive();
                        if(solved){rrt.seed(seed,bestObjective);
                            const TransitionSearchPopulation::Fitness initialFitness{bestScore,bestDepth,std::isfinite(bestDepth)};
                            if(!directedEvolution){ga.guide(seed,initialFitness);de.guide(seed,initialFitness);cma.guide(seed,initialFitness);}}
                        const char* strategyNames[]={"local","genetic","differential_evolution","cma_es","rrt_refine","seed_pool"};
                        nlohmann::json strategies=nlohmann::json::object();
                        for(const auto* name:strategyNames)strategies[name]={{"attempts",0},{"improvements",0}};
                        PointSearchSchedule schedule(request.pointSearchStartStrategy,request.pointSearchPopulationStrategy);
                        int ikMisses=0;
                        Eigen::Vector3d effectiveDirection=Eigen::Vector3d::Zero();
                        const auto poseKey=[](const Eigen::Quaterniond& rotation,double distance,const Eigen::Vector3d& position) {
                            std::string key;auto q=rotation.coeffs().eval();if(rotation.w()<0)q=-q;
                            for(int j=0;j<4;++j)key+=std::to_string(std::llround(q[j]*1e8))+":";
                            for(int j=0;j<3;++j)key+=std::to_string(std::llround(position[j]*1e9))+":";
                            return key+":"+std::to_string(std::llround(distance*1e9));
                        };
                        visited[poseKey(initialRotation,bestSprayDistance,bestPosition)]={bestScore,bestDepth,std::isfinite(bestDepth)};
                        int iterationsCompleted=0,candidatesProposed=0;
                        // Refinement is cheap only after a physical feasible root exists.
                        // A disconnected/colliding initial root keeps full exploration
                        // coverage; finding it must not lose the original fallback.
                        const int explorationSize=collisionGenetic?
                            (singleCoverage?static_cast<int>(std::min<std::size_t>(sphericalSeeds.size(),static_cast<std::size_t>(std::numeric_limits<int>::max()))):
                             request.pointSearchOuterRound>=6?std::max(8000,request.pointSearchBatchSize):request.pointSearchBatchSize):request.pointSearchBatchSize;
                        const int defaultBatchSize=request.pointSearchRefineFeasible && solved?std::min(2048,request.pointSearchBatchSize):request.pointSearchBatchSize;
                        int batchSize=collisionGenetic?explorationSize:defaultBatchSize;
                        const auto proposalRotation=[&](const TransitionSearchPopulation::X& x) {
                            if(singleCoverage) {
                                constexpr double pi=3.1415926535897932384626433832795;
                                const Eigen::Vector3d v0=detail::sphericalSearchAxis(initial.linear(),request.sprayAxis);
                                Eigen::Vector3d e1=initial.linear().col(0)-initial.linear().col(0).dot(v0)*v0;
                                if(e1.norm()<1e-9)e1=initial.linear().col(1)-initial.linear().col(1).dot(v0)*v0;
                                if(e1.norm()<1e-9) {
                                    const Eigen::Vector3d fallback=std::abs(v0.dot(Eigen::Vector3d::UnitX()))<.9?Eigen::Vector3d::UnitX():Eigen::Vector3d::UnitY();
                                    e1=fallback-fallback.dot(v0)*v0;
                                }
                                e1.normalize();
                                const Eigen::Vector3d e2=v0.cross(e1).normalized();
                                const double theta=std::clamp(x[0],0.,1.)*maxAngle*pi/180.;
                                const double phi=std::fmod(std::max(0.,x[1]),1.)*2.*pi;
                                const Eigen::Vector3d direction=(std::cos(theta)*v0+
                                    std::sin(theta)*std::cos(phi)*e1+
                                    std::sin(theta)*std::sin(phi)*e2).normalized();
                                const Eigen::Vector3d desiredAxis=-direction;
                                const Eigen::Vector3d sourceAxis=initialRotation*request.sprayAxis;
                                const Eigen::Quaterniond align=Eigen::Quaterniond::FromTwoVectors(sourceAxis,desiredAxis);
                                const Eigen::Quaterniond base=(align*initialRotation).normalized();
                                const double roll=(x[2]+1.)*.5*2.*pi;
                                return (Eigen::Quaterniond(Eigen::AngleAxisd(roll,desiredAxis))*base).normalized();
                            }
                            if(collisionGenetic && !transition)return CollisionGeneticPopulation::rotation(reference,x,angleLimit);
                            const Eigen::Vector3d rv=x.head<3>()*angleLimit;
                            return Eigen::Quaterniond(reference*Eigen::Quaterniond(Eigen::AngleAxisd(rv.norm(),rv.norm()>1e-12?rv.normalized():Eigen::Vector3d::UnitX())));
                        };
                        int refinementStagnation=0;bool refinementPlateau=false;double refinementBatchStart=bestObjective;
                        double refineIkSeconds=0,refineCollisionSeconds=0;
                        int active=schedule.begin();
                        using PreparedBatch=std::pair<std::vector<TransitionSearchPopulation::X>,std::uint64_t>;
                        std::future<PreparedBatch> explorationWork,optimizationWork;
                        unsigned explorationBatch=0,localBatch=0;bool optimizationTurn=true;
                        const auto startExploration=[&]() {
                            const auto explicitSeeds=request.pointSearchInitialSeeds.empty()?std::vector<std::vector<double>>{}:request.pointSearchInitialSeeds[layer.pointIndex];
                            const unsigned ordinal=explorationBatch++;const auto pointIndex=layer.pointIndex;
                            const auto sequence=request.pointSearchSequence;
                            return std::async(std::launch::async,[explicitSeeds,sphericalSeeds,maxAngle,lowerDistance,upperDistance,ordinal,pointIndex,sequence,batchSize,transition,transitionBox,collisionGenetic,singleCoverage,randomSeed]() {
                                if(singleCoverage && ordinal==0) {
                                    std::vector<TransitionSearchPopulation::X> out;
                                    out.reserve(sphericalSeeds.size());
                                    constexpr double pi=3.1415926535897932384626433832795;
                                    const double angle=maxAngle*pi/180.;
                                    for(const auto& seed:sphericalSeeds) {
                                        TransitionSearchPopulation::X x=TransitionSearchPopulation::X::Zero();
                                        x[0]=angle>1e-12?std::clamp(seed.theta/angle,0.,1.):0.;
                                        x[1]=std::fmod(seed.phi/(2.*pi)+1.,1.);
                                        x[2]=std::clamp(seed.roll/pi-1.,-1.,1.);
                                        x[3]=upperDistance>lowerDistance?2.*(seed.distance-lowerDistance)/(upperDistance-lowerDistance)-1.:0.;
                                        out.push_back(x);
                                    }
                                    return PreparedBatch{std::move(out),0};
                                }
                                if(collisionGenetic)return PreparedBatch{CollisionGeneticPopulation::exploration(batchSize,randomSeed,ordinal,transition,transitionBox),0};
                                std::vector<TransitionSearchPopulation::X> out;out.reserve(batchSize);
                                // Equal-volume, low-discrepancy coverage in source-anchored
                                // rotation-vector space and authorized distance interval.
                                // Translation covers the full authorized box, or a volume-
                                // uniform ellipsoid. No clipping of a cube onto its surface.
                                for(int slot=0;slot<batchSize;++slot) {
                                    const std::uint64_t n=std::uint64_t(ordinal)*batchSize+slot+1+7919ULL*unsigned(pointIndex)+1000003ULL*unsigned(sequence);
                                    const unsigned trial=ordinal*batchSize+slot;
                                    // Explicit caller anchors are unverified proposals, never parents.
                                    // Production generates the full batch natively with an empty pool.
                                    if(trial<explicitSeeds.size()) {
                                        TransitionSearchPopulation::X x;for(int j=0;j<7;++j)x[j]=explicitSeeds[trial][j];
                                        out.push_back(TransitionSearchPopulation::repair(x,transitionBox));
                                    } else out.push_back(TransitionSearchPopulation::exploration(n,transition,transitionBox));
                                }
                                return PreparedBatch{std::move(out),0};
                            });
                        };
                        const auto startOptimization=[&]() {
                            if(collisionGenetic)return std::async(std::launch::async,[snapshot=genetic,batchSize,generation=evolutionCompleted]() mutable {return PreparedBatch{snapshot.offspring(batchSize,generation),0};});
                            const int mode=(request.nativeGpuIk || request.pointSearchRefineFeasible)?4:schedule.begin();
                            if(mode==4)return std::async(std::launch::async,[snapshot=rrt,batchSize,round=iterationsCompleted,refining=request.pointSearchRefineFeasible](){return snapshot.refinementBatch(batchSize,round);});
                            if(mode>=1 && mode<=3) {
                                const auto snapshot=mode==1?ga:mode==2?de:cma;
                                return std::async(std::launch::async,[snapshot,mode](){return snapshot.proposalBatch(mode);});
                            }
                            TransitionSearchPopulation::X local=TransitionSearchPopulation::X::Zero();
                            const Eigen::AngleAxisd rv(reference.conjugate()*bestRotation);
                            local.head<3>()=rv.axis()*rv.angle()/angleLimit;
                            local[3]=upperDistance>lowerDistance?2*(bestSprayDistance-lowerDistance)/(upperDistance-lowerDistance)-1:0;
                            if(transition)local.tail<3>()=normalizedPosition(bestPosition);
                            const unsigned serial=localBatch++;
                            return std::async(std::launch::async,[local,serial,batchSize,transition,transitionBox]() {
                                std::vector<TransitionSearchPopulation::X> out;out.reserve(batchSize);
                                for(int i=0;i<batchSize;++i) {
                                    const auto cover=TransitionSearchPopulation::exploration(
                                        static_cast<std::uint64_t>(serial)*static_cast<std::uint64_t>(batchSize)+static_cast<std::uint64_t>(i)+1,
                                        transition,transitionBox);
                                    auto x=local;
                                    for(int j=0;j<(transition?7:4);++j)x[j]=.92*local[j]+.08*cover[j];
                                    out.push_back(TransitionSearchPopulation::repair(x,transitionBox));
                                }
                                return PreparedBatch{std::move(out),0};
                            });
                        };
                        for(int iteration=0;iteration<pointAttempts && !stop() && !expired();++iteration) {
                            if(singleCoverage) {
                                const int evolutionSize=std::max(1,std::min(256,explorationSize));
                                batchSize=iterationsCompleted==0?explorationSize:evolutionSize;
                            } else batchSize=collisionGenetic?(solved?256:explorationSize):defaultBatchSize;
                            const int batchTrialBase=candidatesProposed;
                            // Two bounded, independent proposal producers overlap with
                            // native checking. The mutable detector remains on this thread.
                            const bool collisionCoveragePending=collisionGenetic && explorationCompleted==0;
                            if(((!request.nativeGpuIk && !request.pointSearchRefineFeasible) || !solved || collisionCoveragePending) && !explorationWork.valid())explorationWork=startExploration();
                            if(solved && (!collisionGenetic || explorationCompleted>0) && !optimizationWork.valid())optimizationWork=startOptimization();
                            const bool optimizing=solved && (!collisionGenetic || explorationCompleted>0) &&
                                (request.nativeGpuIk || request.pointSearchRefineFeasible || optimizationTurn);
                            refinementBatchStart=bestObjective;
                            const bool exploring=!optimizing;
                            active=exploring?5:collisionGenetic?1:(request.nativeGpuIk || request.pointSearchRefineFeasible)?4:schedule.begin();
                            auto& work=optimizing?optimizationWork:explorationWork;
                            while(work.wait_for(std::chrono::milliseconds(2))!=std::future_status::ready && !stop() && !expired()){}
                            if(stop()||expired())break;
                            auto prepared=work.get();
                            TransitionSearchPopulation* batchPopulation=collisionGenetic?nullptr:active==1?&ga:active==2?&de:active==3?&cma:nullptr;
                            if(batchPopulation)batchPopulation->adoptSampler(prepared.second);
                            if(active==4)rrt.adoptSampler(prepared.second);
                            if(exploring)explorationWork=startExploration();

                            // Freeze one warm seed for this complete proposal batch.
                            // No GA/DE/CMA/RRT feedback or scene mutation runs on IK lanes.
                            struct PoseBatchEntry {
                                bool requested=false;
                                robottrajectory::TimedCartesianPoint point;
                                CartesianMultiIkResult ik;
                                std::vector<detail::BatchStateQuery> measurements;
                            };
                            std::vector<PoseBatchEntry> poseBatch(parallelPointIk?batchSize:0);
                            if(parallelPointIk) {
                                const auto batchStarted=std::chrono::steady_clock::now();
                                std::set<std::string> unique;
                                for(int slot=0;slot<batchSize && !stop() && !expired();++slot) {
                                    const auto& x=prepared.first.at(slot);
                                    const Eigen::Vector3d rv=x.head<3>()*angleLimit;
                                    Eigen::Quaterniond rotation=proposalRotation(x);
                                    rotation.normalize();
                                    const double distance=lowerDistance+(x[3]+1)*.5*(upperDistance-lowerDistance);
                                    Eigen::Vector3d position=transition?Eigen::Vector3d(center+transitionFrame*transitionScale.cwiseProduct(x.tail<3>())):bestPosition;
                                    if(transition && !inTransitionBounds(layer.pointIndex,position))continue;
                                    if(collisionGenetic && !transition?x.head<3>().cwiseAbs().maxCoeff()>1.+1e-10:reference.angularDistance(rotation)>maxAngle*pi/180+1e-10)continue;
                                    if(fixedSpray)position=sprayTargets[layer.pointIndex]-distance*rotation.toRotationMatrix()*request.sprayAxis;
                                    const auto key=poseKey(rotation,distance,position);
                                    if(visited.count(key) || !unique.insert(key).second)continue;
                                    auto& item=poseBatch[slot];item.requested=true;
                                    item.point=source.cartesianControlPoints.points[layer.pointIndex];
                                    item.point.tcpPose.linear()=rotation.toRotationMatrix();
                                    if(transition || fixedSpray)item.point.tcpPose.translation()=position;
                                }
                                if(request.progress)emitProgress(nlohmann::json{{"type","point_ik_batch_started"},{"point_index",layer.pointIndex},{"workers",6},{"batch_size",batchSize}}.dump());
                                std::vector<std::vector<std::vector<double>>> gpuRoots;
                                if(request.nativeGpuIk) {
                                    gpuRoots.resize(batchSize);
                                    // Preserve the CPU search's adaptive seed budget,
                                    // batching both groups across distinct target poses.
                                    for(int broad=0;broad<2;++broad) {
                                        std::vector<robottrajectory::TimedCartesianPoint> devicePoints;
                                        std::vector<std::size_t> slots;
                                        for(std::size_t i=0;i<poseBatch.size();++i)if(poseBatch[i].requested) {
                                            const bool expand=ikMisses>=4 || (batchTrialBase+int(i))%16==15;
                                            if(expand!=bool(broad))continue;
                                            slots.push_back(i);devicePoints.push_back(poseBatch[i].point);
                                        }
                                        auto roots=gpuPoseRoots(devicePoints,warm,80,broad?8:1);
                                        for(std::size_t i=0;i<slots.size();++i)gpuRoots[slots[i]]=std::move(roots[i]);
                                    }
                                }
                                std::atomic<bool> cancelBatch{stop()||expired()};
                                std::atomic<int> executed{0};
                                std::vector<std::future<void>> lanes;
                                for(int lane=0;lane<6;++lane) {
                                    auto options=ikOptions;
                                    const auto chain=fastChains[lane];
                                    options.model.worldForwardKinematics=[chain](const auto& q){return chain->forward(q);};
                                    options.model.worldGeometricJacobian=[chain](const auto& q,const auto& tcp,auto& jacobian){return chain->jacobian(q,tcp,jacobian);};
                                    options.parallelModels.clear();options.cachedCandidates.clear();options.devicePoseCandidates.clear();options.preferredJoints={warm};options.model.seedJoints=warm;
                                    options.maxIterations=80;options.progress={};options.layerReady={};options.acceptCandidate={};
                                    options.cancelled=[&cancelBatch](){return cancelBatch.load();};
                                    lanes.push_back(std::async(std::launch::async,[&,lane,options]() mutable {
                                        StoredMotionPlan plan;plan.robotId=source.robotId;plan.jointNames=source.jointNames;
                                        plan.cartesianControlPoints.points.resize(1);
                                        for(int slot=lane;slot<batchSize && !cancelBatch.load();slot+=6) {
                                            auto& item=poseBatch[slot];if(!item.requested)continue;
                                            plan.cartesianControlPoints.points[0]=item.point;
                                            const int trial=batchTrialBase+slot;
                                            options.seedCount=(ikMisses>=4 || trial%16==15)?8:1;
                                            if(request.nativeGpuIk){options.cachedCandidatesOnly=true;options.cachedCandidates={gpuRoots[slot]};}
                                            ++executed;
                                            item.ik=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options);
                                        }
                                    }));
                                }
                                std::exception_ptr laneError;
                                for(auto& lane:lanes) {
                                    while(lane.wait_for(std::chrono::milliseconds(2))!=std::future_status::ready)
                                        if(stop()||expired())cancelBatch.store(true);
                                    try{lane.get();}catch(...){cancelBatch.store(true);if(!laneError)laneError=std::current_exception();}
                                }
                                if(laneError)std::rethrow_exception(laneError);
                                ikTrials+=executed.load();
                                const double ikBatchSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-batchStarted).count();
                                // All IK lanes have joined before any collision work.
                                // Replay against the original scene before measurements.
                                std::vector<detail::BatchStateTask> tasks;
                                for(auto& item:poseBatch)if(!item.ik.layers.empty()) {
                                    auto& candidates=item.ik.layers.front().candidates;
                                    candidates.erase(std::remove_if(candidates.begin(),candidates.end(),[&](const auto& c) {
                                        if(!branchEligible(c.joints))return true;
                                        const auto actual=fk(c.joints);
                                        const bool exact=(actual.translation()-item.point.tcpPose.translation()).norm()<=ikOptions.positionTolerance &&
                                            Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(item.point.tcpPose.linear()))<=ikOptions.orientationTolerance;
                                        return !exact || !flangeInSafetyCone(layer.pointIndex,c.joints) || !stateValid(c.joints,false);
                                    }),candidates.end());
                                    // A Cartesian seed can have several IK
                                    // roots. The single-point collision stage
                                    // deliberately validates one deterministic
                                    // representative root only; branch
                                    // expansion is deferred to the later
                                    // continuity stage.
                                    if(request.singlePointCoverage && candidates.size()>1) {
                                        std::stable_sort(candidates.begin(),candidates.end(),[&](const auto& a,const auto& b) {
                                            auto cost=[&](const auto& q) {
                                                double value=0.;
                                                for(std::size_t j=0;j<q.size() && j<warm.size();++j)value+=std::pow(q[j]-warm[j],2);
                                                return value;
                                            };
                                            const double ca=cost(a.joints),cb=cost(b.joints);
                                            if(ca!=cb)return ca<cb;
                                            return a.joints<b.joints;
                                        });
                                        candidates.resize(1);
                                    }
                                    for(const auto& c:candidates){detail::BatchStateTask task;task.joints=c.joints;tasks.push_back(std::move(task));}
                                }
                                const auto collisionStarted=std::chrono::steady_clock::now();
                                auto measured=queryBatch.states(tasks,request.minimumClearance,expired);
                                collisionQueries+=static_cast<int>(std::count_if(measured.begin(),measured.end(),[](const auto& sample){return sample.measured;}));
                                std::size_t offset=0;
                                for(auto& item:poseBatch)if(!item.ik.layers.empty()) {
                                    for(std::size_t c=0;c<item.ik.layers.front().candidates.size();++c)item.measurements.push_back(std::move(measured.at(offset++)));
                                }
                                refineIkSeconds+=ikBatchSeconds;
                                refineCollisionSeconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-collisionStarted).count();
                                if(request.progress)emitProgress(nlohmann::json{{"type","point_ik_batch"},{"point_index",layer.pointIndex},
                                    {"engine","actual_model_tcp_chain"},{"workers",6},{"batch_size",batchSize},{"ik_calls",executed.load()},
                                    {"ik_seconds",ikBatchSeconds},{"collision_candidates",tasks.size()},
                                    {"collision_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-collisionStarted).count()},
                                    {"feedback_order","proposal_order"},{"warm_seed_policy","frozen_per_batch"}}.dump());
                                if(cancelBatch.load() || stop() || expired())break;
                            }
                            int completedCandidates=0;bool batchFeedbackComplete=true;
                            for(int slot=0;slot<batchSize && !stop() && !expired();++slot) {
                            const int trial=batchTrialBase+slot;
                            ++candidatesProposed;
                            // Completed candidates include exact cached measurements and constraint rejections.
                            struct CandidateCompletion {int& n;~CandidateCompletion(){++n;}} completion{completedCandidates};
                            TransitionSearchPopulation* population=collisionGenetic?nullptr:active==1?&ga:active==2?&de:active==3?&cma:nullptr;
                            strategies[strategyNames[active]]["attempts"]=strategies[strategyNames[active]].value("attempts",0)+1;
                            const auto& x=prepared.first[slot];
                            if(population)population->measuredCandidate(x,active);
                            const Eigen::Vector3d rv=x.head<3>()*angleLimit;
                            Eigen::Quaterniond proposed=proposalRotation(x);
                            double trialSprayDistance=lowerDistance+(x[3]+1)*.5*(upperDistance-lowerDistance);
                            Eigen::Vector3d trialPosition=transition?Eigen::Vector3d(center+transitionFrame*transitionScale.cwiseProduct(x.tail<3>())):bestPosition;
                            if(transition && !inTransitionBounds(layer.pointIndex,trialPosition)) {if(population)population->tell({});schedule.feedback(false);continue;}
                            proposed.normalize();
                            if(collisionGenetic && !transition?x.head<3>().cwiseAbs().maxCoeff()>1.+1e-10:reference.angularDistance(proposed)>maxAngle*pi/180+1e-10){if(population)population->tell({});continue;}
                            if(fixedSpray)trialPosition=sprayTargets[layer.pointIndex]-trialSprayDistance*proposed.toRotationMatrix()*request.sprayAxis;
                            const auto key=poseKey(proposed,trialSprayDistance,trialPosition);
                            const auto cached=visited.find(key);
                            if(cached!=visited.end()){if(population)population->tell(cached->second);schedule.feedback(false);continue;}
                            if(visited.size()>=32768)visited.erase(visited.begin());
                            visited[key]={};
                            ++attempts;
                            auto point=source.cartesianControlPoints.points[layer.pointIndex];point.tcpPose.linear()=proposed.toRotationMatrix();
                            if(transition)point.tcpPose.translation()=trialPosition;
                            if(fixedSpray)point.tcpPose.translation()=sprayTargets[layer.pointIndex]-trialSprayDistance*point.tcpPose.linear()*request.sprayAxis;
                            CartesianMultiIkResult trialIk;
                            if(parallelPointIk)trialIk=std::move(poseBatch.at(slot).ik);
                            else {
                            auto localPlan=source;localPlan.cartesianControlPoints.points={point};
                            auto localOptions=ikOptions;localOptions.cachedCandidates.clear();localOptions.devicePoseCandidates.clear();localOptions.preferredJoints={warm};
                            localOptions.seedCount=(ikMisses>=4 || trial%16==15)?8:1;localOptions.maxIterations=80;
                            localOptions.model.seedJoints=warm;localOptions.progress={};localOptions.layerReady={};localOptions.acceptCandidate={};
                            localOptions.cancelled=[&](){return stop()||expired();};
                            ++ikTrials;
                            trialIk=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(localPlan,localOptions);
                            }
                            if(!parallelPointIk && !trialIk.layers.empty()) {
                                auto& roots=trialIk.layers.front().candidates;
                                roots.erase(std::remove_if(roots.begin(),roots.end(),[&](const auto& c){return !branchEligible(c.joints);}),roots.end());
                            }
                            if(trialIk.layers.empty() || trialIk.layers.front().candidates.empty()) {
                                if(stop()||expired()){batchFeedbackComplete=false;break;}
                                if(population)population->tell({});schedule.feedback(false);++ikMisses;
                                rememberTrial({{"attempt",attempts},{"strategy",strategyNames[active]},{"position_m",{point.tcpPose.translation().x(),point.tcpPose.translation().y(),point.tcpPose.translation().z()}},{"reason","ik_search_failed"}});continue;
                            }
                            ikMisses=0;
                            auto candidates=trialIk.layers.front().candidates;
                            candidates.erase(std::remove_if(candidates.begin(),candidates.end(),[&](const auto& c) {
                                return !flangeInSafetyCone(layer.pointIndex,c.joints) || !stateValid(c.joints,false);
                            }),candidates.end());
                            if(candidates.empty()) {
                                if(population)population->tell({});
                                schedule.feedback(false);
                                rememberTrial({{"attempt",attempts},{"strategy",strategyNames[active]},
                                    {"position_m",{point.tcpPose.translation().x(),point.tcpPose.translation().y(),point.tcpPose.translation().z()}},
                                    {"reason","flange_safety_cone"},{"valid",false}});
                                continue;
                            }
                            // Validate one representative IK root per unique
                            // Cartesian seed. This keeps the OpenMP collision
                            // workload proportional to geometric seeds rather
                            // than the number of IK branches.
                            if(request.singlePointCoverage && candidates.size()>1) {
                                std::stable_sort(candidates.begin(),candidates.end(),[&](const auto& a,const auto& b) {
                                    auto cost=[&](const auto& q) {
                                        double value=0.;
                                        for(std::size_t j=0;j<q.size() && j<warm.size();++j)value+=std::pow(q[j]-warm[j],2);
                                        return value;
                                    };
                                    const double ca=cost(a.joints),cb=cost(b.joints);
                                    if(ca!=cb)return ca<cb;
                                    return a.joints<b.joints;
                                });
                                candidates.resize(1);
                            }
                            std::vector<detail::BatchStateTask> trialTasks;
                            for(const auto& c:candidates){detail::BatchStateTask task;task.joints=c.joints;trialTasks.push_back(std::move(task));}
                            auto trialMeasurements=parallelPointIk?std::move(poseBatch.at(slot).measurements):queryBatch.states(trialTasks,request.minimumClearance,expired);
                            if(!parallelPointIk)collisionQueries+=static_cast<int>(std::count_if(trialMeasurements.begin(),trialMeasurements.end(),[](const auto& sample){return sample.measured;}));
                            std::size_t measuredOrdinal=0;
                            std::vector<std::string> trialReasons;std::vector<double> trialDistances;
                            std::string bestReason="ik_search_failed";
                            double score=-3,clearance=std::numeric_limits<double>::quiet_NaN(),depth=std::numeric_limits<double>::quiet_NaN();std::vector<double> trialWarm;
                            for(const auto& candidate:candidates) {
                                if(stop()||expired())break;
                                stateFailure.clear();
                                const auto& measured=trialMeasurements.at(measuredOrdinal++);
                                if(!measured.measured)break;
                                const auto actual=fk(candidate.joints);
                                const bool aimed=!fixedSpray || (actual.translation()+trialSprayDistance*actual.linear()*request.sprayAxis-sprayTargets[layer.pointIndex]).norm()<=request.maximumTcpPositionDeviation;
                                const bool stateOk=aimed && stateValid(candidate.joints,true,&measured);
                                auto connection=stateOk?continuityReason(layer.pointIndex,candidate.joints):std::string();
                                const bool valid=stateOk && connection.empty();
                                const auto nearest=measured.nearest;
                                double distance=nearest.valid?nearest.distanceMeters:std::numeric_limits<double>::quiet_NaN();
                                if(valid && layer.pointIndex < result.safeCandidateCounts.size())
                                    ++result.safeCandidateCounts[layer.pointIndex];
                                if(valid)
                                    recordSafeCandidateParameters(layer.pointIndex,source.cartesianControlPoints.points[layer.pointIndex].tcpPose,
                                        point.tcpPose,trialSprayDistance,distance);
                                if(stateOk && !connection.empty())stateFailure=connection;
                                if(!aimed)stateFailure="spray_target_error";
                                std::string reason=valid?std::string():stateFailure;
                                if(!valid && reason.empty())reason="not_checked";
                                hadCollision=hadCollision || reason=="state_in_collision" || isVirtualBaffleFailure(reason);
                                distance=!isVirtualBaffleFailure(reason) && nearest.valid?nearest.distanceMeters:std::numeric_limits<double>::quiet_NaN();
                                trialReasons.push_back(reason);trialDistances.push_back(distance);
                                const double rank=sourceObjective && valid?2+1/(1+objective(proposed,trialSprayDistance,point.tcpPose.translation(),candidate.joints)):pointSearchRank(valid,reason,distance);
                                const double measuredDepth=isVirtualBaffleFailure(reason)?std::numeric_limits<double>::quiet_NaN():measured.penetration;
                                if(rank>score || (rank==score && std::isfinite(measuredDepth) && (!std::isfinite(depth) || measuredDepth<depth))){score=rank;depth=measuredDepth;clearance=distance;trialWarm=candidate.joints;bestReason=reason;}
                            }
                            if(trialReasons.size()!=candidates.size()){batchFeedbackComplete=false;break;}
                            const bool improved=score>=2 ? (bestScore<2 || (collisionGenetic?objective(proposed,trialSprayDistance,point.tcpPose.translation(),trialWarm)<bestObjective:preference(proposed,trialSprayDistance,point.tcpPose.translation())<preference(bestRotation,bestSprayDistance,bestPosition))) :
                                (bestScore<2 && (score>bestScore+1e-12 || (score==-1 && bestScore==-1 && std::isfinite(depth) && std::isfinite(bestDepth) && depth<bestDepth-1e-9)));
                            if(collisionGenetic && score>=2)genetic.accepted(x,objective(proposed,trialSprayDistance,point.tcpPose.translation(),trialWarm));
                            if(score>=2 && firstFeasibleMs<0){firstFeasibleMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();firstFeasibleBatch=iterationsCompleted+1;}
                            if(active==4 && score>=2)rrt.accepted(x,objective(proposed,trialSprayDistance,point.tcpPose.translation(),trialWarm));
                            visited[key]={score,depth,std::isfinite(depth)};
                            if(population)population->tell(visited[key]);
                            schedule.feedback(improved);
                            if(improved)strategies[strategyNames[active]]["improvements"]=strategies[strategyNames[active]].value("improvements",0)+1;
                            if(request.progress && trialWarm.size()==6) {
                                const auto previewNow=std::chrono::steady_clock::now();
                                if(previewNow-lastSearchPreview>=std::chrono::milliseconds(100)) {
                                    emitProgress(nlohmann::json{{"type","preview_state"},{"q_rad",trialWarm},
                                        {"phase","point_search_trial"},{"point_index",layer.pointIndex},
                                        {"valid",score>=2},{"rejection",bestReason}}.dump());
                                    lastSearchPreview=previewNow;
                                }
                            }
                            rememberTrial({{"attempt",attempts},{"strategy",strategyNames[active]},{"position_m",{point.tcpPose.translation().x(),point.tcpPose.translation().y(),point.tcpPose.translation().z()}},{"min_distance_m",clearance},{"rejection",bestReason},{"distance_scope","selected_detectors_only; unavailable_for_virtual_baffle_failure"},{"improved",improved},{"valid",score>=2},
                                {"measured_penetration_m",std::isfinite(depth)?nlohmann::json(depth):nlohmann::json(nullptr)},{"q_rad",trialWarm},{"orientation_delta_xyzw",{(initialRotation.conjugate()*proposed).x(),(initialRotation.conjugate()*proposed).y(),(initialRotation.conjugate()*proposed).z(),(initialRotation.conjugate()*proposed).w()}},{"position_delta_tcp_m",{(initial.linear().transpose()*(point.tcpPose.translation()-initial.translation())).x(),(initial.linear().transpose()*(point.tcpPose.translation()-initial.translation())).y(),(initial.linear().transpose()*(point.tcpPose.translation()-initial.translation())).z()}},{"objective_cost",objective(proposed,trialSprayDistance,point.tcpPose.translation(),trialWarm)},{"reference_angle_deg",reference.angularDistance(proposed)*180/pi},{"spray_distance_mm",trialSprayDistance*1000}});
                            if(score>=2) {
                                const Eigen::AngleAxisd sourceDelta(reference.conjugate()*proposed);
                                TransitionSearchPopulation::X shared=TransitionSearchPopulation::X::Zero();
                                shared.head<3>()=sourceDelta.axis()*sourceDelta.angle()/angleLimit;
                                shared[3]=upperDistance>lowerDistance?2*(trialSprayDistance-lowerDistance)/(upperDistance-lowerDistance)-1:0;
                                if(transition)shared.tail<3>()=normalizedPosition(trialPosition);
                                if(!directedEvolution){ga.guide(shared,visited[key]);de.guide(shared,visited[key]);cma.guide(shared,visited[key]);}
                                if(!collisionGenetic && active!=4 && score>=2)rrt.seed(shared,objective(proposed,trialSprayDistance,point.tcpPose.translation(),trialWarm));
                            }
                            if(improved) {
                                const Eigen::AngleAxisd effectiveStep(bestRotation.conjugate()*proposed);
                                effectiveDirection=effectiveStep.angle()>1e-12?effectiveStep.axis():Eigen::Vector3d::Zero();
                                bestObjective=objective(proposed,trialSprayDistance,point.tcpPose.translation(),trialWarm);
                                bestScore=score;bestDepth=depth;bestDistance=clearance;bestRotation=proposed;bestPosition=point.tcpPose.translation();bestSprayDistance=trialSprayDistance;warm=trialWarm;
                                if(collisionGenetic && score>=2)for(std::size_t k=0;k<candidates.size();++k)if(trialReasons[k].empty() && candidates[k].joints==trialWarm) {
                                    if(k){std::swap(candidates[0],candidates[k]);std::swap(trialReasons[0],trialReasons[k]);std::swap(trialDistances[0],trialDistances[k]);}break;
                                }
                                layer.candidates=std::move(candidates);layer.truncated=trialIk.layers.front().truncated;
                                layer.message="Point-local search selected measured improvement; see point_search_reports.";
                                reasons=std::move(trialReasons);distances=std::move(trialDistances);
                                if(score>=2 && request.progress) {
                                    nlohmann::json event={{"type","online_candidate_layer"},{"point_index",layer.pointIndex},{"position_m",{bestPosition.x(),bestPosition.y(),bestPosition.z()}},{"quaternion_xyzw",{bestRotation.x(),bestRotation.y(),bestRotation.z(),bestRotation.w()}},{"spray_distance_mm",bestSprayDistance*1000},{"accepted_pose",true},{"orientation_delta_xyzw",{(initialRotation.conjugate()*bestRotation).x(),(initialRotation.conjugate()*bestRotation).y(),(initialRotation.conjugate()*bestRotation).z(),(initialRotation.conjugate()*bestRotation).w()}},{"position_delta_tcp_m",{(initial.linear().transpose()*(bestPosition-initial.translation())).x(),(initial.linear().transpose()*(bestPosition-initial.translation())).y(),(initial.linear().transpose()*(bestPosition-initial.translation())).z()}},{"candidates",nlohmann::json::array()}};
                                    for(std::size_t ci=0;ci<layer.candidates.size();++ci)
                                        event["candidates"].push_back({{"q_rad",layer.candidates[ci].joints},{"valid",reasons[ci].empty()},{"rejection",reasons[ci]}});
                                    emitProgress(event.dump());
                                }
                                if(request.progress)emitProgress(nlohmann::json{{"type","preview_state"},{"q_rad",warm}}.dump());
                            }
                            if(request.progress && (improved || attempts%8==0))
                                emitProgress(nlohmann::json{{"type","point_search"},{"point_index",layer.pointIndex},{"attempts",attempts},
                                    {"strategy",strategyNames[active]},{"outer_round",request.pointSearchOuterRound},{"phase",exploring?"批量探索":"算法优化"},
                                    {"iterations_completed",iterationsCompleted},{"iteration_budget",pointAttempts},{"batch_size",batchSize},
                                    {"candidates_proposed",candidatesProposed},{"candidate_checks",collisionQueries},{"budget_unit","completed_native_batch"},{"stop_reason","running"},
                                    {"best_distance_m",bestDistance},{"solved",bestScore>=2},{"distance_plateau",bestScore==-1}}.dump());
                            if(bestScore>=2)solved=true;

                        }
                            if(solved)optimizationTurn=!optimizing;
                            if(completedCandidates==batchSize && batchFeedbackComplete) {
                                ++iterationsCompleted;
                                if(collisionGenetic){if(optimizing)++evolutionCompleted;else ++explorationCompleted;}
                                if(request.progress)emitProgress(nlohmann::json{{"type","point_search"},{"point_index",layer.pointIndex},
                                    {"outer_round",request.pointSearchOuterRound},{"phase",exploring?"批量探索":"算法优化"},
                                    {"strategy",strategyNames[active]},{"iterations_completed",iterationsCompleted},{"iteration_budget",pointAttempts},
                                    {"batch_size",batchSize},{"budget_unit","completed_native_batch"},{"candidates_proposed",candidatesProposed},{"candidate_checks",collisionQueries},
                                    {"solved",solved},{"stop_reason","running"}}.dump());
                            }
                            // A point that has no collision-free seed after
                            // the complete deterministic coverage proceeds to
                            // the next point; it does not receive evolution.
                            if(singleCoverage && iterationsCompleted>=1 && !solved) {
                                evolutionBudgetReached=true;
                                break;
                            }
                            // Baseline search ends at its first feasible pose. RRT is
                            // reserved for the separate global refinement stage.
                            if(!collisionGenetic && request.nativeGpuIk && request.controlPointsOnly && request.independentPointsOnly && !request.pointSearchRefineFeasible && solved)break;
                            if(collisionGenetic && evolutionCompleted>=
                                (singleCoverage?request.pointSearchEvolutionRounds:2)) {evolutionBudgetReached=true;break;}
                            if(!collisionGenetic && (request.nativeGpuIk || request.pointSearchRefineFeasible) && solved && iterationsCompleted>=2) {
                                const double improvement=refinementBatchStart-bestObjective;
                                refinementStagnation=improvement<=std::max(1e-12,refinementBatchStart*1e-5)?refinementStagnation+1:0;
                                if(refinementStagnation>=2 || bestObjective<=1e-12){refinementPlateau=true;break;}
                            }
                        }
                        const Eigen::Quaterniond delta=initialRotation.conjugate()*bestRotation;
                        const Eigen::Vector3d positionDelta=initial.linear().transpose()*(bestPosition-initial.translation());
                        result.pointSearchReports.push_back(nlohmann::json{{"point_index",layer.pointIndex},{"attempts",attempts},
                            {"outer_round",request.pointSearchOuterRound},{"phase",solved?"算法优化":"批量探索"},{"strategy",strategyNames[active]},{"iterations_completed",iterationsCompleted},{"iteration_budget",pointAttempts},{"batch_size",batchSize},{"budget_unit","completed_native_batch"},{"candidates_proposed",candidatesProposed},{"candidate_checks",collisionQueries},{"budget_unit","completed_native_batch"},{"proposal_execution","parallel_producers_ordered_pose_feedback"},{"ik_execution",request.nativeGpuIk?"cuda_actual_model_all_seeds":parallelPointIk?"actual_model_tcp_chain_batch":"original_serial_fallback"},{"ik_workers",parallelPointIk?6:1},{"seed_parent_policy",request.requiredFanucConfiguration.empty()?"measured_feasible_only":"measured_feasible_AND_main_configuration"},{"required_fanuc_configuration",request.requiredFanucConfiguration},{"feasible_seed_count",collisionGenetic?genetic.size():directedEvolution?rrt.entries().size():ga.feasibleParentCount()},{"exploration_distribution",collisionGenetic?(transition?"attitude_grid_3d_x_distance_16_strata_plus_xyz_low_discrepancy":"attitude_grid_3d_x_distance_16_strata"):"measured_feasible_parent_evolution"},{"detector_execution","cpu_bvh_openmp_private_scenes"},{"detector_workers",queryBatch.workerCount()},{"initially_or_during_search_in_collision",hadCollision},{"strategies",strategies},{"ik_trials",ikTrials},{"collision_queries",collisionQueries},{"solved",solved},{"best_distance_m",bestDistance},
                            {"measured_penetration_m",std::isfinite(bestDepth)?nlohmann::json(bestDepth):nlohmann::json(nullptr)},
                            {"stop_reason",stop()?"cancelled":expired()?"time_budget":evolutionBudgetReached?"evolution_budget":refinementPlateau?"objective_plateau":"iteration_budget"},
                            {"refine_ik_seconds",refineIkSeconds},{"refine_collision_seconds",refineCollisionSeconds},{"refinement_policy",collisionGenetic?"collision_genetic_elitist_v1":"source_directed_multiroot_v8"},{"refinement_enabled",!collisionGenetic && directedEvolution && request.pointSearchRefineFeasible},
                            {"collision_genetic_enabled",collisionGenetic},{"representative_configuration_only",request.singlePointCoverage},{"collision_queries_per_geometric_seed",request.singlePointCoverage?nlohmann::json(1):nlohmann::json(nullptr)},{"scoring_policy",collisionGenetic?"continuity40_spray30_position15_rotation15_v1":"source_position_priority"},{"continuity_score_neighbors",int(!scorePrevious.empty())+int(!scoreNext.empty())},{"rotation_convention",collisionGenetic && !transition?"R_original*Rx(x)*Ry(y)*Rz(z); each axis bounded":"source_relative_rotation_vector"},
                            {"first_feasible_ms",firstFeasibleMs},{"first_feasible_batch",firstFeasibleBatch},{"exploration_batch_size",explorationSize},
                            {"evolution_batch_size",collisionGenetic?256:0},{"evolution_budget",collisionGenetic?2:0},{"evolution_completed",evolutionCompleted},{"exploration_completed",explorationCompleted},{"initial_objective_cost",initialObjective},{"objective_cost",bestObjective},{"rrt_nodes",rrt.entries().size()},{"rrt_node_limit",directedEvolution?256:4096},{"trial_history_limit",512},{"proposal_memo_limit",32768},{"rrt_scope","accepted pose endpoints only; search links are not motion certificates"},
                            {"distance_plateau",bestScore==-1},{"orientation_delta_xyzw",{delta.x(),delta.y(),delta.z(),delta.w()}},
                            {"point_type",transition?2:(!request.pointTypes.empty()?request.pointTypes[layer.pointIndex]:0)},{"position_delta_tcp_m",{positionDelta.x(),positionDelta.y(),positionDelta.z()}},{"position_m",{bestPosition.x(),bestPosition.y(),bestPosition.z()}},{"fixed_spray_target",fixedSpray},{"spray_distance_mm",bestSprayDistance*1000},{"max_angle_deg",maxAngle},
                            {"spray_target_error_mm",fixedSpray && !warm.empty()?nlohmann::json(1000*(fk(warm).translation()+bestSprayDistance*fk(warm).linear()*request.sprayAxis-sprayTargets[layer.pointIndex]).norm()):nlohmann::json(nullptr)},
                            {"elapsed_ms",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count()},
                            {"trials",history}}.dump());
                        if(request.progress)emitProgress(nlohmann::json{{"type","point_search"},{"point_index",layer.pointIndex},
                            {"outer_round",request.pointSearchOuterRound},{"phase",solved?"算法优化":"批量探索"},{"strategy",strategyNames[active]},
                            {"iterations_completed",iterationsCompleted},{"iteration_budget",pointAttempts},{"batch_size",batchSize},
                            {"candidate_checks",collisionQueries},{"budget_unit","completed_native_batch"},{"solved",solved},
                            {"stop_reason",stop()?"cancelled":expired()?"time_budget":evolutionBudgetReached?"evolution_budget":refinementPlateau?"objective_plateau":"iteration_budget"}}.dump());
                        result.candidateCounts[layer.pointIndex]=layer.candidates.size();
                    }
                    if(hardPointContinuity) {
                        selectedPredecessors.erase(request.pointSearchSourceIndices[layer.pointIndex]);
                        for(std::size_t ci=0;ci<reasons.size();++ci)if(reasons[ci].empty()) {
                            selectedPredecessors[request.pointSearchSourceIndices[layer.pointIndex]]=layer.candidates[ci].joints;break;
                        }
                    }
                    result.candidateRejections.push_back(std::move(reasons));
                    result.candidateDistances.push_back(std::move(distances));
                    ++checkedPoints;
                    if(std::any_of(result.candidateRejections.back().begin(),result.candidateRejections.back().end(),
                        [](const auto& reason){return reason.empty();})) ++passedPoints;
                    // Publish before the next layer can enter a long local search.
                    const bool pointNowPassed=std::any_of(result.candidateRejections.back().begin(),result.candidateRejections.back().end(),[](const auto& reason){return reason.empty();});
                    if(streamingPoints && pointNowPassed && !pointPassed[layer.pointIndex]) {
                        pointPassed[layer.pointIndex]=true;++streamPassed;
                    }
                    // Compact native interval scans publish counters only;
                    // never serialize one candidate layer per dense pose.
                    if(request.progress && !request.compactTransport) {
                        nlohmann::json event={{"type","online_candidate_layer"},{"point_index",layer.pointIndex},{"candidates",nlohmann::json::array()}};
                        for(std::size_t ci=0;ci<layer.candidates.size();++ci)
                            event["candidates"].push_back({{"q_rad",layer.candidates[ci].joints},{"valid",result.candidateRejections.back()[ci].empty()},{"rejection",result.candidateRejections.back()[ci]}});
                        emitProgress(event.dump());
                    }
                    const bool emitPointProgress = request.progress &&
                        (!request.compactTransport || checkedPoints==ik.layers.size() || checkedPoints%5000==0);
                    if(emitPointProgress)
                        emitProgress(nlohmann::json{{"type","point_validation"},{"reused_candidates",reusedCandidates},{"fresh_candidates",freshCandidates},{"checked",streamingPoints?std::max(streamChecked,checkedPoints):checkedPoints},
                            {"point_index",layer.pointIndex},{"initial_candidate_feedback_complete",true},{"initial_candidate_feedback",initialFeedback},{"initial_candidate_checks",initialCandidateChecks},{"point_passed",std::any_of(result.candidateRejections.back().begin(),result.candidateRejections.back().end(),[](const auto& reason){return reason.empty();})},
                            {"passed",streamingPoints?streamPassed:passedPoints},{"total",ik.layers.size()},
                            {"scope","point_candidates_only; continuous_path_and_independent_replay_pending"}}.dump());
                }
            }
            // Point-batch validation may append an approximate GPU/Geo root
            // after the initial IK layer message was assigned. Normalize the
            // exported message at the final serialization boundary so a layer
            // with a retained candidate cannot report a stale no-root warning.
            for(auto& layer : ik.layers) {
                if(!layer.candidates.empty() && layer.message == "No valid root found within search budget/range.") {
                    layer.message = "Approximate numerical candidate retained; collision validation pending.";
                }
            }
            if(request.returnCandidates)snapshotCandidateIk();
            if(request.independentPointsOnly) {
                timing("candidate_validation",result.candidateRejections.size());
                if(stop())return fail("cancelled","Point batch cancelled.");
                result.success=std::all_of(result.candidateRejections.begin(),result.candidateRejections.end(),
                    [](const auto& reasons){return std::any_of(reasons.begin(),reasons.end(),[](const auto& reason){return reason.empty();});});
                result.diagnostics.push_back({"point_batch_only","Only supplied independent points checked; no connectivity or interior certificate."});
                return result;
            }
            timing("candidate_validation",result.candidateRejections.size());
            // Construct L samples by actual-model IK, never by joint-linear FK.
            // A bounded greedy continuation can fail; failure is not proof of no path.
            const bool strictProbe=interiorProbe && !collisionOnly;
            if(strictProbe && !verifiedFanucBranchModel(document,basePath,source.robotId,source.jointNames))
                return fail("trajectory_branch_model_unverified","Strict trajectory review requires a verified controller branch model.");
            const auto sameBranch=[&](const std::vector<double>& a,const std::vector<double>& b) {
                if(!strictProbe)return true;
                try{return m710ControllerConfiguration(a).substr(0,5)==m710ControllerConfiguration(b).substr(0,5);}
                catch(const std::exception&){return false;}
            };
            const auto endpointEdgeOnce=[&](std::size_t index,const std::vector<double>& start,
                                         const std::vector<double>& end,robottrajectory::JointTrajectory& output,unsigned refinement) {
                output.points.clear();
                auto* local=local_search_probe::active;
                if(local && local->reuse && index<local->keys.size()) {
                    const auto found=local->passed.find(local->keys[index]);
                    if(found!=local->passed.end()){output=found->second;++local->hits;return true;}
                }
                const double begin=source.cartesianControlPoints.points[index].time;
                const double finish=source.cartesianControlPoints.points[index+1].time;
                const double dt=finish-begin;
                double delta=0;
                for(std::size_t j=0;j<dimension;++j)delta=std::max(delta,std::abs(end[j]-start[j]));
                double n=externalValidationSteps(delta,dt,request.validationJointStep,validationTimeStep);
                if(interiorProbe) {
                    const auto& a=source.cartesianControlPoints.points[index].tcpPose;
                    const auto& b=source.cartesianControlPoints.points[index+1].tcpPose;
                    n=std::max({1.0,collisionOnly?1.0:std::ceil(dt/validationTimeStep),std::ceil(delta/request.validationJointStep),
                        std::ceil((b.translation()-a.translation()).norm()/request.interiorTranslationStep),
                        std::ceil(Eigen::Quaterniond(a.linear()).angularDistance(Eigen::Quaterniond(b.linear()))/request.interiorRotationStep)});
                }
                if(strictProbe)n*=std::pow(2.0,double(refinement));
                const auto reject=[&](const char* reason){stateFailure=reason;reportFailure(index,reason);++result.rejectedEdges;return false;};
                if(strictProbe)for(std::size_t j=0;j<dimension;++j)if(std::abs(end[j]-start[j])>jointDeltaLimits[j]+1e-12)return reject("endpoint_actual_joint_delta_exceeded");
                if(!sameBranch(start,end))return reject("controller_configuration_discontinuity");
                if(!std::isfinite(n) || n>double(request.maxSamplesPerEdge))return reject("endpoint_sample_limit");
                const bool joint=jointAt(finish);
                if(interiorProbe && joint) {
                    // TCP chords between J endpoints do not bound the curved FK
                    // path. Refine the unwrapped joint path against actual FK.
                    for(;;) {
                        bool spacing=true;auto previousPose=fk(start);
                        for(std::size_t sample=1;sample<=static_cast<std::size_t>(n);++sample) {
                            if(stop())return reject("cancelled");
                            auto q=start;const double fraction=double(sample)/n;
                            for(std::size_t j=0;j<dimension;++j)q[j]+=fraction*(end[j]-start[j]);
                            const auto pose=fk(q);
                            if((pose.translation()-previousPose.translation()).norm()>request.interiorTranslationStep+1e-12 ||
                               Eigen::Quaterniond(pose.linear()).angularDistance(Eigen::Quaterniond(previousPose.linear()))>request.interiorRotationStep+1e-12) {spacing=false;break;}
                            previousPose=pose;
                        }
                        if(spacing)break;
                        n*=2;
                        if(!std::isfinite(n) || n>double(request.maxSamplesPerEdge))return reject("endpoint_sample_limit");
                    }
                }
                const auto valid=[&](const std::vector<double>& q,double time) {
                    if(!stateValid(q,!interiorProbe)){reportFailure(index,stateFailure);return false;}
                    if(q.size()!=dimension || !std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);}))return false;
                    for(std::size_t j=0;j<dimension;++j)
                        if(q[j]<ikOptions.lower[j] || q[j]>ikOptions.upper[j])return false;
                    if(collisionOnly)return true;
                    const auto actual=fk(q);
                    const bool original=std::any_of(controls.begin(),controls.end(),[&](const auto& p){return std::abs(p.time-time)<=1e-10;});
                    if(!joint || original) {
                        const auto target=poseAtTime(time);
                        if((actual.translation()-target.translation()).norm()>request.maximumTcpPositionDeviation ||
                            Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()))>request.maximumTcpOrientationDeviation)return false;
                    }
                    return sprayValidAt(actual,time);
                };
                if(!valid(start,begin))return reject("endpoint_state_invalid");
                output.points.emplace_back();output.points.back().time=begin;output.points.back().q=start;
                for(std::size_t s=1;s<=static_cast<std::size_t>(n);++s) {
                    if(stop())return reject("cancelled");
                    const double t=double(s)/n,time=begin+t*dt;
                    const auto previous=output.points.back();
                    std::vector<double> q;
                    if(s==static_cast<std::size_t>(n))q=end;
                    else if(joint || (!fixed.empty() && !interiorProbe)) {
                        q.resize(dimension);
                        for(std::size_t j=0;j<dimension;++j)q[j]=start[j]+t*(end[j]-start[j]);
                    } else {
                        auto point=controls.front();point.time=time;point.tcpPose=poseAtTime(time);
                        if(!collisionOnly && !sprayValidAt(point.tcpPose,time))return reject("endpoint_definition_incompatible");
                        auto local=source;local.cartesianControlPoints.points={point};
                        auto options=ikOptions;
                        options.cachedCandidates.clear();options.devicePoseCandidates.clear();options.preferredJoints={previous.q};
                        options.neighbourSeeds.clear();options.branchExpansionPoints.clear();
                        if(collisionOnly)options.neighbourSeeds={{start,end}};
                        options.model.seedJoints=previous.q;options.progress={};options.layerReady={};options.acceptCandidate={};
                        auto predicted=start;
                        for(std::size_t j=0;j<dimension;++j)predicted[j]+=t*(end[j]-start[j]);
                        const auto choose=[&](const auto& solved) {
                            double best=std::numeric_limits<double>::infinity();
                            if(!solved.layers.empty())for(const auto& c:solved.layers.front().candidates) {
                                double cost=0;bool admissible=true;
                                for(std::size_t j=0;j<dimension;++j) {
                                    const double dq=std::abs(c.joints[j]-previous.q[j]);cost+=dq*dq;
                                    if(!collisionOnly && (dq>request.validationJointStep+1e-12 || dq>jointDeltaLimits[j] ||
                                        (!graph.maxJointVelocities.empty() && dq>graph.maxJointVelocities[j]*(time-previous.time))))admissible=false;
                                }
                                if(admissible && sameBranch(previous.q,c.joints) && cost<best && valid(c.joints,time)){q=c.joints;best=cost;}
                            }
                        };
                        choose(ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(local,options));
                        // A failed tracker is unknown, not a collision or proof of no path.
                        // Try a joint-space predictor before bounded adaptive subdivision.
                        if(q.empty() && strictProbe && !stop()) {
                            options.preferredJoints={predicted};options.model.seedJoints=predicted;
                            options.neighbourSeeds={{previous.q,start,end}};
                            choose(ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(local,options));
                        }
                        if(q.empty())return reject("endpoint_ik_continuation_failed");
                    }
                    double actualDelta=0;
                    for(std::size_t j=0;j<dimension;++j) {
                        const double dq=std::abs(q[j]-previous.q[j]);actualDelta=std::max(actualDelta,dq);
                        if(!collisionOnly && (dq>request.validationJointStep+1e-12 || dq>jointDeltaLimits[j] ||
                           (!graph.maxJointVelocities.empty() && dq>graph.maxJointVelocities[j]*(time-previous.time))))
                            return reject("endpoint_actual_joint_step_exceeded");
                    }
                    if(!sameBranch(previous.q,q))return reject("controller_configuration_discontinuity");
                    if(!collisionOnly && rejectedConnection(previous.q,q))return reject("controller_connection_failed");
                    if(!valid(q,time))return reject("endpoint_state_invalid");
                    // Independently check the executable joint-linear chord between IK samples.
                    const double sub=collisionOnly?1.0:externalValidationSteps(actualDelta,time-previous.time,request.validationJointStep,validationTimeStep);
                    if(!std::isfinite(sub) || sub>double(request.maxSamplesPerEdge))return reject("endpoint_sample_limit");
                    for(std::size_t k=1;k<static_cast<std::size_t>(sub);++k) {
                        const double u=double(k)/sub;auto probe=q;
                        for(std::size_t j=0;j<dimension;++j)probe[j]=previous.q[j]+u*(q[j]-previous.q[j]);
                        const double probeTime=previous.time+u*(time-previous.time);
                        if(!valid(probe,probeTime))return reject("endpoint_chord_deviation_or_state_invalid");
                        if(interiorProbe) {output.points.emplace_back();output.points.back().time=probeTime;output.points.back().q=probe;}
                    }
                    // Keep exactly the ordinary sequential L IK continuation.
                    // History selects collision queries; it never seeds IK.
                    if(local && interiorProbe && !local->risks.empty()) {
                        ++local->samples;
                        bool risky=false;
                        for(double risk:local->risks)if(risk>=begin && risk<=finish) {
                            const auto center=static_cast<long long>(std::llround((risk-begin)/dt*n));
                            if(std::abs(static_cast<long long>(s)-center)<=1){risky=true;break;}
                        }
                        if(risky) {
                            ++local->checks;
                            if(!stateValid(q,true)) {
                                // A history witness must describe a measured collision/clearance failure.
                                // Cancellation, singularity and unresolved IK are ordinary failures.
                                const bool measuredRejection=stateFailure=="state_in_collision" ||
                                    stateFailure=="virtual_baffle_collision" ||
                                    stateFailure=="clearance_violation";
                                if(measuredRejection && !stop()) {
                                    local->early=true;local->time=time;local->q=q;local->reason=stateFailure;local->edge=index;
                                }
                                return false;
                            }
                        }
                    }
                    output.points.emplace_back();output.points.back().time=time;output.points.back().q=std::move(q);
                }
                return true;
            };
            const auto endpointEdge=[&](std::size_t index,const std::vector<double>& start,
                                        const std::vector<double>& end,robottrajectory::JointTrajectory& output) {
                // Sampling thresholds control resolution; they are not physical limits.
                // Retry only unresolved IK/sample spacing. Limits, branch, collision and
                // process endpoint failures are never relaxed by subdivision.
                for(unsigned refinement=0;;++refinement) {
                    const auto retryBegin=std::chrono::steady_clock::now();
                    const bool edgeValid=endpointEdgeOnce(index,start,end,output,refinement);
                    if(refinement){++retryAttempts;retrySeconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-retryBegin).count();}
                    if(edgeValid){stateFailure.clear();return true;}
                    // Do not retry after a measured early rejection: its witness is final.
                    if((local_search_probe::active && local_search_probe::active->early) ||
                        !strictProbe || stop() || refinement>=4 ||
                        (stateFailure!="endpoint_ik_continuation_failed" && stateFailure!="endpoint_actual_joint_step_exceeded"))return false;
                    if(request.progress)emitProgress(nlohmann::json{{"type","interior_adaptive_retry"},
                        {"edge",index},{"refinement",refinement+1},{"reason",stateFailure}}.dump());
                }
            };
            if(interiorProbe) {
                result.plan=source;result.plan.trajectory.points.clear();
                std::vector<detail::BatchStateTask> tasks;
                std::vector<std::pair<std::size_t,double>> sampleIds;
                bool complete=true;
                std::map<std::size_t,robottrajectory::JointTrajectory> reusableEdges,sampledEdges;
                auto* local=local_search_probe::active;
                auto lastInteriorPreview=std::chrono::steady_clock::now()-std::chrono::seconds(1);
                std::vector<std::size_t> order;
                for(std::size_t i=0;i+1<count;++i)order.push_back(i);
                if(local && !local->risks.empty())std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){
                    const auto risky=[&](auto i){return std::any_of(local->risks.begin(),local->risks.end(),[&](double t){return t>=controls[i].time && t<=controls[i+1].time;});};
                    return risky(a)>risky(b);
                });
                struct ReadyEdge {bool valid=false;robottrajectory::JointTrajectory sampled;std::string failure;};
                std::map<std::size_t,ReadyEdge> readyEdges;
                if(readyBatch && (!local || local->risks.empty())) {
                    std::vector<std::function<void()>> jobs;
                    for(const auto i:order){
                        if(local && local->reuse && (local->failed.count(local->keys.at(i)) || local->passed.count(local->keys.at(i))))continue;
                        jobs.push_back([&,i](){auto& edge=readyEdges[i];edge.valid=endpointEdge(i,fixed[i].q,fixed[i+1].q,edge.sampled);edge.failure=stateFailure;});
                    }
                    // History-witness mode keeps its existing serial early rejection.
                    // Exact reuse remains in the ordered commit loop below.
                    struct RestoreProbe {local_search_probe::Context* value;~RestoreProbe(){local_search_probe::active=value;}} restoreProbe{local};
                    local_search_probe::active=nullptr;
                    deferEdgeFailures=true;
                    readyBatch->run(jobs);
                    deferEdgeFailures=false;
                    const auto& m=readyBatch->metrics;
                    if(request.progress)emitProgress(nlohmann::json{{"type","ready_ik_batch_profile"},{"jobs",jobs.size()},
                        {"submissions",m.submissions},{"batches",m.batches},{"seeds",m.seeds},{"max_seeds",m.maxSeeds},
                        {"max_requests",m.maxRequests},{"summed_ready_wait_s",m.readyWaitSeconds},{"dispatch_s",m.dispatchSeconds},
                        {"connection_width",128},{"history_mode_batched",false}}.dump());
                }
                std::size_t done=0;
                for(const auto i:order) {
                    if(stop())return fail("cancelled","Interior probe cancelled.");
                    if(local && local->reuse && std::any_of(local->risks.begin(),local->risks.end(),[&](double t){return t>=controls[i].time && t<=controls[i+1].time;})) {
                        const auto hit=local->rejected.find(local->keys.at(i));
                        if(hit!=local->rejected.end()) {
                            ++local->hits;local->early=true;local->edge=i;local->time=hit->second.time;
                            local->q=hit->second.q;local->reason=hit->second.reason;
                            result.success=false;
                            result.diagnostics.push_back({"local_history_reject_v1","Exact-input cached rejection witness; partial only."});
                            return result;
                        }
                    }
                    robottrajectory::JointTrajectory sampled;stateFailure.clear();
                    if(local && local->reuse) {
                        const auto cached=local->failed.find(local->keys.at(i));
                        if(cached!=local->failed.end()) {
                            ++local->hits;complete=false;
                            result.interiorProbeReports.insert(result.interiorProbeReports.end(),cached->second.second.begin(),cached->second.second.end());
                            for(const auto& point:cached->second.first.points)
                                result.plan.trajectory.points.push_back(point);
                            continue;
                        }
                    }
                    bool valid=false;
                    const auto ready=readyEdges.find(i);
                    if(ready!=readyEdges.end()){
                        valid=ready->second.valid;sampled=std::move(ready->second.sampled);stateFailure=ready->second.failure;
                        for(const auto& reason:deferredEdgeFailures[i])reportFailure(i,reason);
                    }
                    else valid=endpointEdge(i,fixed[i].q,fixed[i+1].q,sampled);
                    if(local && local->reuse && !local->early)sampledEdges.emplace(i,sampled);
                    if(local && local->early) {
                        if(local->reuse) {
                            if(local->rejected.size()>=256)local->rejected.erase(local->rejected.begin());
                            local->rejected[local->keys.at(i)]={local->time,local->q,local->reason};
                        }
                        result.success=false;
                        result.diagnostics.push_back({"local_history_reject_v1","Partial rejection only; no full score or path certificate."});
                        return result;
                    }
                    if(local && local->reuse && local->passed.count(local->keys.at(i))) {
                        for(const auto& point:sampled.points)result.plan.trajectory.points.push_back(point);
                        continue;
                    }
                    if(valid && local && local->reuse)reusableEdges.emplace(i,sampled);

                    if(!valid) {
                        complete=false;
                        result.interiorProbeReports.push_back(nlohmann::json{{"edge",i},{"reason",collisionOnly?"collision_sampling_unresolved":"kinematic_connection_failed"},{"state_reason",stateFailure}}.dump());
                    }
                    for(const auto& point:sampled.points) {
                        const double fraction=(point.time-controls[i].time)/(controls[i+1].time-controls[i].time);
                        tasks.push_back({point.q,false,{}});sampleIds.push_back({i,fraction});
                        // Preview is telemetry only: publish the newest sampled state,
                        // never block the six-scene collision batch on rendering.
                        const auto previewNow=std::chrono::steady_clock::now();
                        if(request.progress && (previewNow-lastInteriorPreview>=std::chrono::milliseconds(16) || &point==&sampled.points.back())) {
                            emitProgress(nlohmann::json{{"type","preview_state"},{"q_rad",point.q},
                                {"edge",i},{"fraction",fraction},{"phase","interior_sampling"}}.dump());
                            lastInteriorPreview=previewNow;
                        }
                        result.plan.trajectory.points.push_back(point);
                    }
                    if(request.progress)emitProgress(nlohmann::json{{"type","interior_probe_progress"},{"done",++done},{"total",count-1},{"phase","sampling"}}.dump());
                }
                std::stable_sort(result.plan.trajectory.points.begin(),result.plan.trajectory.points.end(),[](const auto& a,const auto& b){return a.time<b.time;});
                auto& orderedPoints=result.plan.trajectory.points;
                orderedPoints.erase(std::unique(orderedPoints.begin(),orderedPoints.end(),[](const auto& a,const auto& b){return a.time==b.time;}),orderedPoints.end());
                // One native six-scene OpenMP batch; never mutate the visible scene.
                const auto measured=allCollisionQueries.states(tasks,request.minimumClearance,{},false);
                if(measured.size()!=tasks.size())return fail("local_probe_incomplete","Incomplete collision batch; no reuse allowed.");
                for(std::size_t i=0;i<measured.size();++i) {
                    const auto& m=measured[i];
                    if(!m.measured || !m.validation.valid) {
                        reusableEdges.erase(sampleIds[i].first);
                        complete=false;
                        const auto tcp=worldFromFrame.inverse()*fk(tasks[i].joints);
                        const Eigen::Quaterniond orientation(tcp.linear());
                        result.interiorProbeReports.push_back(nlohmann::json{{"edge",sampleIds[i].first},{"fraction",sampleIds[i].second},
                            {"position_m",{tcp.translation().x(),tcp.translation().y(),tcp.translation().z()}},
                            {"quaternion_xyzw",{orientation.x(),orientation.y(),orientation.z(),orientation.w()}},
                            {"reason",m.measured?m.validation.diagnosticCode:"not_checked"}}.dump());
                    }
                }
                if(local && local->reuse && !stop())for(auto& entry:reusableEdges) {
                    if(local->passed.size()>=256)local->passed.erase(local->passed.begin());
                    local->passed[local->keys.at(entry.first)]=std::move(entry.second);
                }
                // Cache complete measured failures too: they remain fitness, never acceptance.
                if(local && local->reuse && !stop() && std::all_of(measured.begin(),measured.end(),[](const auto& v){return v.measured;})) {
                    std::map<std::size_t,std::vector<std::string>> failures;
                    for(const auto& text:result.interiorProbeReports) {
                        const auto row=nlohmann::json::parse(text);
                        const auto edge=row.at("edge").get<std::size_t>();
                        if(sampledEdges.count(edge))failures[edge].push_back(text);
                    }
                    for(auto& entry:failures) {
                        // IK failures also emit adaptive-retry diagnostics/counters;
                        // retain those by recomputing them. Only fully measured
                        // collision/clearance rows have a self-contained result.
                        if(!std::all_of(entry.second.begin(),entry.second.end(),[](const auto& text){
                            const auto row=nlohmann::json::parse(text);
                            return row.contains("fraction") && !row.contains("state_reason") && row.value("reason",std::string())!="not_checked";
                        }))continue;
                        if(local->failed.size()>=256)local->failed.erase(local->failed.begin());
                        local->failed[local->keys.at(entry.first)]={std::move(sampledEdges.at(entry.first)),std::move(entry.second)};
                    }
                }
                std::stable_sort(result.interiorProbeReports.begin(),result.interiorProbeReports.end(),[](const auto& a,const auto& b){
                    const auto x=nlohmann::json::parse(a),y=nlohmann::json::parse(b);
                    return x.at("edge").template get<std::size_t>()<y.at("edge").template get<std::size_t>();
                });
                result.success=complete && !stop();result.cancelled=stop();
                if(strictProbe)result.diagnostics.push_back({"trajectory_review_30hz_v2","All anchors and L interior samples; actual unwrapped continuity, controller branch, state/singularity, control-point process bounds, clearance and collision gates; adaptive IK/spacing retries; no interior spray obligation; time step echoed; no CNT certificate."});
                if(collisionOnly)result.diagnostics.push_back({"sparse_collision_only_v1","Collision/optional clearance only; no continuity, singularity, velocity, acceleration or controller/CNT certificate; unresolved IK is not a pass."});
                result.diagnostics.push_back({"sparse_interior_probe_v1","Exact anchored L-IK/J-joint spatial samples; six-lane IK and OpenMP collision; no controller/CNT certificate."});
                return result;
            }
            graph.edgeAdmissible=[&](std::size_t index,const CartesianIkCandidate& a,const CartesianIkCandidate& b) {
                if(rejectedConnection(a.joints,b.joints)) {
                    reportFailure(index,"controller_connection_failed"); ++result.rejectedEdges; return false;
                }
                if(request.controlPointsOnly) return true;
                if(endpointDefined) {
                    robottrajectory::JointTrajectory sampled;
                    return endpointEdge(index,a.joints,b.joints,sampled);
                }
                double delta=0;
                for(std::size_t j=0;j<dimension;++j) { delta=std::max(delta,std::abs(b.joints[j]-a.joints[j])); }
                const double dt=source.cartesianControlPoints.points[index+1].time-source.cartesianControlPoints.points[index].time;
                const double steps=externalValidationSteps(delta,dt,request.validationJointStep,validationTimeStep);
                if(!std::isfinite(steps) || steps>double(request.maxSamplesPerEdge)) { ++result.rejectedEdges; return false; }
                const auto& from=source.cartesianControlPoints.points[index].tcpPose;
                const auto& to=source.cartesianControlPoints.points[index+1].tcpPose;
                std::vector<detail::BatchStateTask> interiorTasks;
                for(std::size_t sample=1;sample<static_cast<std::size_t>(steps);++sample) {
                    const double u=double(sample)/steps;
                    std::vector<double> q(dimension);
                    for(std::size_t j=0;j<dimension;++j)q[j]=a.joints[j]+u*(b.joints[j]-a.joints[j]);
                    interiorTasks.push_back({std::move(q),false,{}});
                }
                const auto interiorMeasurements=allCollisionQueries.states(interiorTasks,request.minimumClearance,{},false);
                for(std::size_t s=1;s<static_cast<std::size_t>(steps);++s) {
                    const double t=double(s)/steps;
                    std::vector<double> q(dimension);
                    for(std::size_t j=0;j<dimension;++j) { q[j]=a.joints[j]+t*(b.joints[j]-a.joints[j]); }
                    if(!stateValid(q,true,&interiorMeasurements[s-1])) { reportFailure(index,stateFailure); ++result.rejectedEdges; return false; }
                    // Only a destination explicitly marked as a free transition may use J.
                    // State/limit/collision checks above still apply to every interior sample.
                    if(jointMotion(index+1)) continue;
                    const auto actual=fk(q);
                    const Eigen::Quaterniond target=Eigen::Quaterniond(from.linear()).slerp(t,Eigen::Quaterniond(to.linear()));
                    if((actual.translation()-((1-t)*from.translation()+t*to.translation())).norm()>request.maximumTcpPositionDeviation ||
                        Eigen::Quaterniond(actual.linear()).angularDistance(target)>request.maximumTcpOrientationDeviation) {
                        reportFailure(index,"tcp_interpolation_deviation"); ++result.rejectedEdges; return false;
                    }
                }
                return true;
            };
            // Edge trials are work telemetry, not a reachable or accepted path.
            const auto checkEdge=graph.edgeAdmissible;
            std::size_t liveEdges=0,livePassedEdges=0;
            auto lastEdgePublish=std::chrono::steady_clock::now();
            graph.edgeAdmissible=[&,checkEdge](std::size_t index,const CartesianIkCandidate& a,const CartesianIkCandidate& b) {
                const bool valid=checkEdge(index,a,b);
                ++liveEdges;if(valid)++livePassedEdges;
                const auto now=std::chrono::steady_clock::now();
                if(request.progress && (liveEdges==1 || now-lastEdgePublish>=std::chrono::milliseconds(200))) {
                    emitProgress(nlohmann::json{{"type","connection_check"},{"point_index",index},{"checked",liveEdges},
                        {"passed",livePassedEdges},{"failed",liveEdges-livePassedEdges}}.dump());
                    lastEdgePublish=now;
                }
                return valid;
            };
            currentPhase="graph_filter";
            if(!graph.nodeAdmissible || !graph.edgeAdmissible || !graph.cancelled || !graph.progress)
                throw std::runtime_error("CPU IK graph callback registration incomplete before filter");
            rws_native_planning::LayeredIkGraphResult paths;
            try {
                paths=ProjectLayeredIkGraph::filter(ik,graph);
            } catch(const std::bad_function_call&) {
                throw std::runtime_error("CPU IK graph callback failed: LayeredIkGraph::filter");
            }
            timing(request.controlPointsOnly?"global_graph":"graph_with_interior_validation",ik.layers.size());
            result.continuousPaths=paths.paths;
            if(request.optimizeAvoidance && !request.controlPointsOnly && !endpointDefined && !stop()) {
                // Keep every requested detector (self, workpiece, tools, fixtures, environment).
                // If no collision-free graph path exists, use continuous IK paths as repair seeds.
                auto seeds=paths;
                if(!seeds.success) {
                    auto relaxed=graph; relaxed.maxPaths=request.optimizationSeedPaths;
                    relaxed.nodeAdmissible=[&](std::size_t,const CartesianIkCandidate& c){return stateValid(c.joints,false);};
                    relaxed.edgeAdmissible={};
                    seeds=ProjectLayeredIkGraph::filter(ik,relaxed);
                }
                const auto poseAt=[&](double time) -> Eigen::Isometry3d {
                    const auto& points=source.cartesianControlPoints.points;
                    auto upper=std::upper_bound(points.begin(),points.end(),time,[](double t,const auto& p){return t<p.time;});
                    if(upper==points.begin()) return points.front().tcpPose;
                    if(upper==points.end()) return points.back().tcpPose;
                    const auto& a=*(upper-1); const auto& b=*upper;
                    const double t=(time-a.time)/(b.time-a.time);
                    Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
                    pose.translation()=(1-t)*a.tcpPose.translation()+t*b.tcpPose.translation();
                    pose.linear()=Eigen::Quaterniond(a.tcpPose.linear()).slerp(t,Eigen::Quaterniond(b.tcpPose.linear())).toRotationMatrix();
                    return pose;
                };
                const auto sampleValid=[&](const std::vector<double>& q,double time) {
                    if(!stateValid(q)) return false;
                    const auto actual=fk(q); const auto target=poseAt(time);
                    return (actual.translation()-target.translation()).norm()<=request.maximumTcpPositionDeviation &&
                        Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()))<=request.maximumTcpOrientationDeviation;
                };
                const auto repairedValid=[&](const robottrajectory::JointTrajectory& trajectory) {
                    const auto& points=trajectory.points;
                    if(points.size()<2 || std::abs(points.front().time-source.cartesianControlPoints.points.front().time)>1e-8 ||
                        std::abs(points.back().time-source.cartesianControlPoints.points.back().time)>1e-8) return false;
                    // Repaired paths may have extra samples. Check rejected connections
                    // at original control times as well as every state/interior sample.
                    std::vector<double> previous;
                    for(const auto& control:source.cartesianControlPoints.points) {
                        auto upper=std::upper_bound(points.begin(),points.end(),control.time,[](double t,const auto& p){return t<p.time;});
                        std::vector<double> q;
                        if(upper==points.begin())q=points.front().q;
                        else if(upper==points.end())q=points.back().q;
                        else {
                            const auto& a=*(upper-1); const auto& b=*upper;
                            if(b.time<=a.time || a.q.size()!=dimension || b.q.size()!=dimension)return false;
                            const double ratio=(control.time-a.time)/(b.time-a.time);
                            q.resize(dimension);
                            for(std::size_t j=0;j<dimension;++j)q[j]=a.q[j]+ratio*(b.q[j]-a.q[j]);
                        }
                        if(!previous.empty() && rejectedConnection(previous,q))return false;
                        previous=std::move(q);
                    }
                    for(std::size_t i=0;i<points.size();++i) {
                        if(stop() || points[i].q.size()!=dimension || !std::isfinite(points[i].time) || !sampleValid(points[i].q,points[i].time)) return false;
                        if(i==0) continue;
                        const auto& a=points[i-1]; const auto& b=points[i];
                        const double dt=b.time-a.time; if(dt<=0) return false;
                        double delta=0;
                        for(std::size_t j=0;j<dimension;++j) {
                            const double dq=std::abs(b.q[j]-a.q[j]);
                            if(dq>jointDeltaLimits[j] || (!graph.maxJointVelocities.empty() && dq>graph.maxJointVelocities[j]*dt)) return false;
                            delta=std::max(delta,dq);
                        }
                        const double steps=externalValidationSteps(delta,dt,request.validationJointStep,validationTimeStep);
                        if(!std::isfinite(steps) || steps>double(request.maxSamplesPerEdge)) return false;
                        for(std::size_t s=1;s<static_cast<std::size_t>(steps);++s) {
                            const double t=double(s)/steps; std::vector<double> q(dimension);
                            for(std::size_t j=0;j<dimension;++j) q[j]=a.q[j]+t*(b.q[j]-a.q[j]);
                            if(!sampleValid(q,a.time+t*dt)) return false;
                        }
                    }
                    return true;
                };
                for(const auto& path:seeds.paths) {
                    if(stop()) break;
                    StoredMotionPlan seed;
                    if(!ProjectTrajectoryInverseKinematics::selectMultiIkTrajectory(ik,path.selections,seed,error)) continue;
                    if(seed.trajectory.points.size()<2) break;
                    ProjectCdfQpRepairOptions options;
                    options.detectorIds=request.collisionDetectorIds;
                    options.detectorId.clear(); options.obstacleId.clear(); options.obstacleRobotSourcePath.clear();
                    options.worldForwardKinematics=fk; options.cancelled=stop;
                    options.previewState=[&](const std::vector<double>& q) {
                        if(request.progress) emitProgress(nlohmann::json{{"type","preview_state"},{"q_rad",q},
                            {"validation","search_candidate_not_accepted"}}.dump());
                    };
                    options.progress=[&](const std::string& message){
                        if(stop()) throw std::runtime_error("Planning cancelled.");
                        if(request.progress) emitProgress(message);
                    };
                    options.apfMaxTcpDeviation=request.maximumTcpPositionDeviation;
                    options.safetyMargin=request.minimumClearance; options.targetClearance=0;
                    options.distanceThreshold=std::numeric_limits<double>::max();
                    options.maxIterations=request.optimizationIterations; options.queryWorkers=1;
                    options.postSmoothingIterations=2; options.retimeOutput=false;
                    options.validationMaxJointStep=request.validationJointStep;
                    const auto repaired=ProjectCdfQpTrajectoryRepairService{}.repair(privateDocument,basePath,
                        source.robotId,source.jointNames,seed.trajectory,options);
                    if(repaired.success && repairedValid(repaired.plan.trajectory)) {
                        result.plan=source; result.plan.trajectory=repaired.plan.trajectory; result.success=true;
                        result.diagnostics.push_back({"avoidance_optimized","Generic multi-detector CDF repair passed independent collision, singularity, velocity and timed TCP validation."});
                        return result;
                    }
                    result.diagnostics.push_back({"avoidance_attempt_rejected","Repair failed or independent timed TCP/singularity/velocity validation rejected its output."});
                }
                // A valid original graph path remains a safe fallback if optimization cannot improve it.
            }
            if(!paths.success) { return fail(paths.cancelled?"cancelled":"no_valid_candidate_path",paths.message,!paths.cancelled); }
            if(stop()) { return fail("cancelled","Evaluation cancelled."); }
            if(!ProjectTrajectoryInverseKinematics::selectMultiIkTrajectory(ik,paths.paths.front().selections,result.plan,error)) {
                return fail("selection_failed",error);
            }
            if(endpointDefined) {
                const auto selected=result.plan.trajectory;
                robottrajectory::JointTrajectory dense=selected;dense.points.clear();
                if(selected.points.size()==1) {
                    if(!stateValid(selected.points.front().q) || !sprayValidAt(fk(selected.points.front().q),selected.points.front().time))
                        return fail("endpoint_state_invalid","Single endpoint failed independent state/target check.");
                    dense=selected;
                }
                for(std::size_t i=1;i<selected.points.size();++i) {
                    robottrajectory::JointTrajectory edge;
                    if(!endpointEdge(i-1,selected.points[i-1].q,selected.points[i].q,edge))
                        return fail("endpoint_path_recheck_failed","Selected endpoint path failed reconstruction and recheck.");
                    if(dense.points.size()+edge.points.size()>1000000)
                        return fail("endpoint_sample_limit","Dense path exceeds one million stored samples.");
                    dense.points.insert(dense.points.end(),edge.points.begin()+(i==1?0:1),edge.points.end());
                }
                result.plan.trajectory=std::move(dense);
                result.diagnostics.push_back({"endpoint_defined_path","L: linear TCP/slerp with actual-model interior IK; J: unwrapped joint path. Endpoint-defined spray targets/distances, not measured surface. Sampled checks only; CNT unverified."});
            }
            result.success=true;
            result.diagnostics.push_back({request.controlPointsOnly?"control_points_valid":"sampled_path_valid",
                request.controlPointsOnly?"Only original control points checked; segment interiors remain unchecked.":
                "Actual-model IK and sampled collision/singularity/TCP checks passed. Acceleration, controller dynamics and continuous collision are not certified."});
            result.diagnostics.push_back({"ik_search_scope",ik.message});
            return result;
        } catch(const std::bad_function_call&) {
            return fail("evaluation_failed", "std::bad_function_call during native phase: " + currentPhase);
        } catch(const std::exception& e) { return fail("evaluation_failed",e.what()); }
    }
}

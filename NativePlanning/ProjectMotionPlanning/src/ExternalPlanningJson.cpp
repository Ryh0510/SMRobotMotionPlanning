#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <NativePlanning/ProjectMotionPlanning/ExternalPlanningJson.h>
#include <NativePlanning/ProjectMotionPlanning/ExternalWorkpiecePlanning.h>
#include <SprayTrajectoryCore/FanucKinematics/FanucKinematicModel.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <stdexcept>
#include <cmath>
#include <limits>
#include "LocalSearchProbe.h"
#include "NativeCollisionWorkflow.h"
#include "CollisionPoseSelection.h"
#include "PlanningArchiveCommit.h"
#include <NativePlanning/ProjectMotionPlanning/TrajectoryOptimization.h>
#include <memory>
#include <array>
#include <fstream>
#include <chrono>
#ifdef _WIN32
#include <windows.h>
#endif
using Json=nlohmann::json;

std::pair<std::size_t,double> rws_native_planning::detail::cntReviewFilterContext() {
    const spraytrajectory::FanucCntV2Options options;
    return {options.filter_n1+options.filter_n2,options.itp_ms*.001};
}
using namespace rws_native_planning;
namespace
{
    Eigen::Isometry3d transform(const simulation_project::TransformDesc& p)
    {
        Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
        t.translation()=Eigen::Vector3d(p.x,p.y,p.z);
        t.linear()=(Eigen::AngleAxisd(p.yaw,Eigen::Vector3d::UnitZ())*
            Eigen::AngleAxisd(p.pitch,Eigen::Vector3d::UnitY())*
            Eigen::AngleAxisd(p.roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
        return t;
    }
    Eigen::Isometry3d userFrame(const simulation_project::ProjectDocument& doc)
    {
        Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
        for(const auto& ext:doc.extensions) if(ext.key=="rws.user_frame") {
            if(ext.version!=1) throw std::runtime_error("Unsupported user frame version");
            const auto p=Json::parse(ext.serializedPayload);
            t.translation()=Eigen::Vector3d(p.at("x").get<double>(),p.at("y").get<double>(),p.at("z").get<double>());
            t.linear()=(Eigen::AngleAxisd(p.at("yaw").get<double>(),Eigen::Vector3d::UnitZ())*
                Eigen::AngleAxisd(p.at("pitch").get<double>(),Eigen::Vector3d::UnitY())*
                Eigen::AngleAxisd(p.at("roll").get<double>(),Eigen::Vector3d::UnitX())).toRotationMatrix();
            if(!t.matrix().allFinite()) throw std::runtime_error("Invalid user frame");
        }
        return t;
    }
    Eigen::Isometry3d pose(const Json& value)
    {
        const auto p=value.at("position_m").get<std::vector<double>>();
        const auto q=value.at("quaternion_xyzw").get<std::vector<double>>();
        if(p.size()!=3 || q.size()!=4) throw std::runtime_error("Pose requires position_m[3], quaternion_xyzw[4].");
        Eigen::Quaterniond rotation(q[3],q[0],q[1],q[2]);
        if(!rotation.coeffs().allFinite() || std::abs(rotation.norm()-1)>1e-6) throw std::runtime_error("Quaternion must be normalized.");
        Eigen::Isometry3d result=Eigen::Isometry3d::Identity();
        result.translation()=Eigen::Vector3d(p[0],p[1],p[2]); result.linear()=rotation.normalized().toRotationMatrix();
        if(!result.matrix().allFinite()) throw std::runtime_error("Non-finite pose.");
        return result;
    }
}

std::string rws_native_planning::runExternalPlanningJson(
    const simulation_project::ProjectDocument& sceneDocument,const std::filesystem::path& projectBasePath,
    const std::string& requestJson,const std::filesystem::path& requestBasePath,
    std::function<bool()> cancelled,std::function<void(const std::string&)> progress,
    std::shared_ptr<CandidateValidationCache> candidateCache,std::string candidateCacheContext,std::string geometryPoolContext)
{
    Json report;
    // SDK jobs run on different threads. Each bounded lane owns its geometry
    // and exact-input cache, keyed by bridge-owned scene/asset byte identity.
    struct ProbeLane {std::mutex mutex;local_search_probe::Context probe;std::string context;};
    static std::array<ProbeLane,7> probeLanes;
    local_search_probe::Context* activeProbe=nullptr;
    std::string* activeContext=nullptr;
    std::unique_lock<std::mutex> probeLock;
    std::unique_ptr<local_search_probe::Scope> probeScope;
    try {
        const Json json=Json::parse(requestJson);
        const auto stopped = [&] { return cancelled && cancelled(); };
        if(stopped() && !json.value("collision_workflow",false))
            return Json{{"success",false},{"cancelled",true}}.dump();
        if(json.value("one_click_optimization",false))
            return runTrajectoryOptimization(sceneDocument,projectBasePath,json.dump(),requestBasePath,cancelled,progress);
        if(json.value("collision_workflow",false)) {
            Json execution={{"gpu_calls",0},{"gpu_seeds",0},{"gpu_max_batch",0},
                {"openmp_workers",0},{"gpu_ik_seconds",0.},{"openmp_collision_seconds",0.}};
            Json latestTrajectory = {{"points", json.at("points")}};
            const auto checkCancelled = [&] {
                if(stopped()) throw std::runtime_error("Collision optimization cancelled");
            };
            // Compact snapshots are separate from resumable caches and carry no
            // acceptance credential. Atomic replacement permits live downloads.
            const auto persistCandidate=[&](const Json& current,const Json& summary,bool reviewed) {
                checkCancelled();
                Json value={{"points",current.at("points")},{"review_complete",reviewed},{"validation_summary",summary},
                    {"validation_status","candidate_unverified"},{"qualified",false}};
                // The live GUI snapshot is only a trajectory-sync artifact.
                // Candidate layers remain in the resumable checkpoint and the
                // full free.oringe archive; copying them here made every
                // status poll synchronously parse/load a 100+ MB archive on
                // the GUI thread and could starve the TCP status channel.
                for(const auto* key:{"candidate_format","candidate_format_version","safe_pose_limit","ignore_joint_limits","frame","robot_id","joint_names","tool_attachment_id"})
                    if(current.contains(key))value[key]=current[key];
                const auto* state=current.contains("collision_workflow_state")?&current.at("collision_workflow_state"):nullptr;
                value["revision"]=state?state->value("round",0):0;
                value["interval_round"]=state?state->value("interval_round",0):0;
                value["search_policy"]=rws_native_planning::detail::intervalSearchPolicy;
                const auto target=requestBasePath/"collision-workflow-latest-trajectory.json";
                const auto temp=requestBasePath/"collision-workflow-latest-trajectory.tmp";
                {std::ofstream out(temp);if(!out || !(out<<value))throw std::runtime_error("Cannot persist current collision trajectory");}
                rws_native_planning::detail::commitPlanningArchive(temp,target,cancelled);
                latestTrajectory = std::move(value);
            };
            const auto evaluate=[&](const Json& child) {
                checkCancelled();
                const bool trajectoryReview=!child.value("single_point_coverage",false) &&
                    !child.value("candidate_pool_retry_trial_batch",false);
                if(trajectoryReview)persistCandidate(child,Json::object(),false);
                Json result;
                Json coverageSummary=Json::object();
                for(int attempt=0;attempt<2;++attempt) {
                    std::size_t calls=0;
                    const auto events=[&](const std::string& event) {
                        if(progress)progress(event);
                        try {
                            const auto e=Json::parse(event);
                            const auto type=e.value("type",std::string());
                            if(type=="acceleration_profile") {
                                calls+=e.value("gpu_calls",std::size_t(0));
                                execution["gpu_calls"]=execution["gpu_calls"].get<std::size_t>()+e.value("gpu_calls",std::size_t(0));
                                execution["gpu_seeds"]=execution["gpu_seeds"].get<std::size_t>()+e.value("gpu_seeds",std::size_t(0));
                                execution["gpu_max_batch"]=std::max(execution["gpu_max_batch"].get<std::size_t>(),e.value("gpu_max_batch",std::size_t(0)));
                                execution["gpu_ik_seconds"]=execution["gpu_ik_seconds"].get<double>()+e.value("upload_workspace_pack_s",0.)+e.value("launch_sync_s",0.)+e.value("download_s",0.);
                            } else if(type=="collision_engine_ready") {
                                execution["openmp_worker_capacity"]=std::max(execution.value("openmp_worker_capacity",0),e.value("workers",0));
                            } else if(type=="collision_batch_execution") {
                                execution["openmp_workers"]=std::max(execution.value("openmp_workers",0),e.value("workers",0));
                            } else if(type=="effective_collision_pairs") {
                                execution["effective_collision_pairs"]=e.at("pairs");
                            }
                            else if(type=="operation_timing" && e.value("operation","")=="collision_clearance_batch")
                                execution["openmp_collision_seconds"]=execution["openmp_collision_seconds"].get<double>()+e.value("seconds",0.);
                            else if(type=="coverage_batch_plan") {
                                if(!execution.contains("coverage_batch_plans"))execution["coverage_batch_plans"]=Json::array();
                                execution["coverage_batch_plans"].push_back(e);
                            }
                            else if(type=="coverage_batch_execution" && e.contains("collision_seconds"))
                            {
                                execution["openmp_collision_seconds"]=execution["openmp_collision_seconds"].get<double>()+e.value("collision_seconds",0.);
                                execution["openmp_workers"]=std::max(execution.value("openmp_workers",0),e.value("openmp_workers",0));
                                for(const auto* key:{"seed_count","passed_seeds","ik_attempts_total","ik_representatives","collision_queries"})
                                    coverageSummary[key]=coverageSummary.value(key,std::size_t(0))+e.value(key,std::size_t(0));
                                if(!execution.contains("coverage_batches"))execution["coverage_batches"]=Json::array();
                                execution["coverage_batches"].push_back({{"geometric_candidates",e.value("seed_count",0)},
                                    {"gpu_seed_rows",e.value("ik_attempts_total",0)},
                                    {"safe_candidates",e.value("passed_seeds",0)},{"openmp_workers",e.value("openmp_workers",0)},
                                    {"ik_seconds",e.value("ik_seconds",0.)},{"collision_seconds",e.value("collision_seconds",0.)},
                                    {"host_seconds",e.value("host_seconds",0.)},{"total_seconds",e.value("total_seconds",0.)},
                                    {"gpu_seed_capacity",e.value("gpu_seed_capacity",std::size_t(0))},
                                    {"geometric_batch_capacity",e.value("geometric_batch_capacity",std::size_t(0))},
                                    {"host_memory_ceiling_percent",80},{"host_batch_budget_bytes",e.value("host_batch_budget_bytes",std::size_t(0))},
                                    {"estimated_host_bytes_per_candidate",e.value("estimated_host_bytes_per_candidate",std::size_t(0))}});
                            }
                        } catch(const Json::exception&) {}
                    };
                    result=Json::parse(runExternalPlanningJson(sceneDocument,projectBasePath,child.dump(),
                        requestBasePath,cancelled,events,{}, {},geometryPoolContext));
                    checkCancelled();
                    if(calls || result.value("cancelled",false) || (cancelled && cancelled()))break;
                    const auto diagnostics=result.value("diagnostics",Json::array());
                    if(std::any_of(diagnostics.begin(),diagnostics.end(),[](const auto& d){return d.value("code",std::string())=="spray_target_error";})) {
                        result["success"]=false;
                        result["error"]="Spray target geometry failed before IK: "+diagnostics.dump();
                        break;
                    }
                    // Re-enter the production runtime discovery once; never
                    // reinterpret a zero-kernel response as successful IK.
                    if(attempt==0) {
                        if(progress)progress(Json{{"type","gpu_backend_retry"},{"attempt",1},{"reason",result}}.dump());
                    } else {
                        result["success"]=false;
                        result["error"]="Native evaluation/check retry executed no CUDA IK kernel; checkpoint retained. "+
                            result.value("error",std::string())+" "+result.value("diagnostics",Json::array()).dump();
                    }
                }
                if(!coverageSummary.empty())result["coverage_summary"]=coverageSummary;
                if(trajectoryReview) {
                    Json summary=Json::object();
                    for(const auto* key:{"success","cancelled","error","collision_intervals","collision_samples","unknown_intervals","unknown_samples","ik_failed_samples","dense_points","collision_ranges","unresolved_ranges"})
                        if(result.contains(key))summary[key]=result[key];
                    persistCandidate(child,summary,!result.contains("error") && !result.value("cancelled",false));
                }
                return result;
            };
            const auto publish=[&](const std::string& event){
                checkCancelled();
                if(progress) progress(event);
            };
            const auto checkpoint=[&](const Json& current) {
                const auto started=std::chrono::steady_clock::now();
                const auto& state=current.at("collision_workflow_state");
                const auto summary=state.value("last_validation_summary",Json::object());
                persistCandidate(current,summary,!summary.empty() && !summary.value("validation_pending",false) && !summary.value("cancelled",false) && !summary.contains("error"));
                const auto archive=requestBasePath/"free.oringe.txt",pending=requestBasePath/"free.oringe.tmp";
                auto candidate=rws_native_planning::detail::collisionWorkflowComputeRequest(current);
                for(const auto* key:{"candidate_layers","candidate_format","candidate_format_version","safe_pose_limit"})
                    if(current.contains(key))candidate[key]=current[key];candidate["qualified"]=false;candidate["success"]=false;candidate["status"]="candidate_unverified";
                {std::ofstream out(pending);if(!out || !(out<<candidate))throw std::runtime_error("Cannot persist candidate pose layers");}
                rws_native_planning::detail::commitPlanningArchive(pending,archive,cancelled);
                if(progress)progress(Json{{"type","trajectory_candidate_snapshot"},{"path",archive.generic_u8string()},{"qualified",false}}.dump());
                const auto target=requestBasePath/"collision-workflow-native-checkpoint.json";
                const auto temp=requestBasePath/"collision-workflow-native-checkpoint.tmp";
                {std::ofstream out(temp);if(!out || !(out<<current))throw std::runtime_error("Cannot persist collision workflow checkpoint");}
                rws_native_planning::detail::commitPlanningArchive(temp,target,cancelled);
                if(progress)progress(Json{{"type","collision_workflow_checkpoint"},
                    {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},
                    {"checkpoint_bytes",std::filesystem::file_size(target)},
                    {"archive_bytes",std::filesystem::file_size(archive)}}.dump());
            };
            Json result;
            try {
                checkCancelled();
                result = runNativeCollisionWorkflow(json,evaluate,publish,checkpoint,cancelled);
            } catch(const std::exception&) {
                if(!stopped()) throw;
            }
            if(stopped()) {
                result = {{"success",false},{"cancelled",true},{"outcome","cancelled"},
                    {"collision_workflow",true},{"final_review_passed",false},{"search_finished",false},
                    {"repaired_request",std::move(latestTrajectory)}};
            }
            result["workflow_execution"]=execution;
            return result.dump();
        }
        if(json.value("gpu_ik_capability_probe",0)==1)
            return Json{{"gpu_ik_cache_only_capability",1},{"cpu_numerical_ik",false}}.dump();
        if(json.contains("local_search_probe_v1")) {
            const auto& options=json.at("local_search_probe_v1");
            if(!json.contains("interior_probe_anchors") || json.contains("workpiece") ||
                json.contains("workpiece_collision_links") || candidateCacheContext.empty())
                throw std::runtime_error("Local SDK probe requires a verified fixed-scene identity");
            if(!json.at("points").is_array() || !json.at("interior_probe_anchors").is_array() ||
                json.at("points").size()<2 || json.at("points").size()!=json.at("interior_probe_anchors").size())
                throw std::runtime_error("Local SDK probe requires one anchor per control point");
            const auto slot=options.at("slot").get<std::size_t>();
            if(slot>=probeLanes.size())throw std::runtime_error("Invalid local SDK lane");
            auto& lane=probeLanes[slot];
            probeLock=std::unique_lock<std::mutex>(lane.mutex);
            auto& probe=lane.probe;auto& probeContext=lane.context;
            activeProbe=&probe;activeContext=&probeContext;
            const auto identity=candidateCacheContext+options.at("context").get<std::string>();
            if(identity!=probeContext){probe=local_search_probe::Context{};probeContext=identity;}
            probe.reuse=options.value("reuse",false);probe.early=false;
            probe.hits=probe.checks=probe.samples=0;probe.q.clear();probe.reason.clear();
            probe.risks=options.value("risk_times",std::vector<double>{});
            for(double t:probe.risks)if(!std::isfinite(t))throw std::runtime_error("Invalid history time");
            auto policy=json;policy.erase("points");policy.erase("interior_probe_anchors");
            policy.erase("local_search_probe_v1");
            probe.keys.clear();
            for(std::size_t i=0;i+1<json.at("points").size();++i)
                probe.keys.push_back(Json{{"scene",identity},{"edge",i},{"context",policy},
                    {"points",Json::array({json["points"][i],json["points"][i+1]})},
                    {"anchors",Json::array({json["interior_probe_anchors"][i],json["interior_probe_anchors"][i+1]})}}.dump());
            probeScope=std::make_unique<local_search_probe::Scope>(probe);
        }
        simulation_runtime::ProjectSimulationRuntime runtime;
        const auto loaded=runtime.loadProject(sceneDocument,projectBasePath);
        if(!loaded.success) throw std::runtime_error(loaded.message);
        if(json.at("version")!=1 && !(json.at("version")==2 && json.value("ik_cached_candidates_only",false))) throw std::runtime_error("Unsupported request version.");
        ExternalTrajectoryEvaluationRequest request;
        request.nativeGpuIk=json.value("native_gpu_ik",false);
        request.nativeAllConfigurationsBatch=json.value("native_all_configurations_batch",false);
        request.diagnoseIkBranches=json.value("diagnose_ik_branches",false);
        // External collision/IK screening ignores physical position limits by
        // default. The final one-click optimizer explicitly sets this false.
        request.ignoreJointLimits=json.value("ignore_joint_limits",true);
        request.retainedSafePoseCount=json.value("retained_safe_pose_count",std::size_t(1));
        if(request.retainedSafePoseCount<1 || request.retainedSafePoseCount>50)
            throw std::runtime_error("retained_safe_pose_count must be 1..50");
        request.collisionGenetic3600=json.value("collision_genetic_3600",false);
        if(json.contains("point_search_next_joints"))request.pointSearchNextJoints=json.at("point_search_next_joints").get<std::vector<std::vector<double>>>();
        request.candidateCache=candidateCache;
        request.candidateCacheContext=std::move(candidateCacheContext);
        request.geometryPoolContext=std::move(geometryPoolContext);
        request.plan.robotId=json.at("robot_id").get<std::string>();
        request.plan.jointNames=json.at("joint_names").get<std::vector<std::string>>();
        if(json.contains("turn_segment_starts"))request.ik.turnSegmentStarts=json.at("turn_segment_starts").get<std::vector<std::size_t>>();
        request.turnPlanningCompleteInput=json.value("turn_planning_complete_input",true);
        request.tcpLinkName=json.value("tcp_link",std::string());
        std::string selectedTool=json.value("tool_attachment_id",std::string());
        if(!selectedTool.empty() && (json.contains("tcp_link") || json.contains("link_from_tcp")))
            throw std::runtime_error("Select saved tool TCP OR explicit tcp_link/link_from_tcp, not both.");
        if(request.tcpLinkName.empty()) {
            std::vector<const simulation_project::MountedAttachmentDesc*> tools;
            for(const auto& a:sceneDocument.mountedAttachments) {
                if(!a.enabled || (!selectedTool.empty() && a.id!=selectedTool)) continue;
                const auto mount=std::find_if(sceneDocument.robotMounts.begin(),sceneDocument.robotMounts.end(),
                    [&](const auto& m){return m.id==a.mountFrameId && m.robotId==request.plan.robotId;});
                const auto asset=std::find_if(sceneDocument.attachmentAssets.begin(),sceneDocument.attachmentAssets.end(),
                    [&](const auto& v){return v.id==a.assetId;});
                if(mount!=sceneDocument.robotMounts.end() && asset!=sceneDocument.attachmentAssets.end() &&
                    (asset->assetKind.empty()?asset->assetType:asset->assetKind)=="tool") tools.push_back(&a);
            }
            if(tools.size()!=1) throw std::runtime_error("Select exactly one enabled tool_attachment_id for this robot.");
            const auto& a=*tools.front(); selectedTool=a.id;
            const auto& mount=*std::find_if(sceneDocument.robotMounts.begin(),sceneDocument.robotMounts.end(),[&](const auto& m){return m.id==a.mountFrameId;});
            const auto& asset=*std::find_if(sceneDocument.attachmentAssets.begin(),sceneDocument.attachmentAssets.end(),[&](const auto& v){return v.id==a.assetId;});
            const simulation_project::AttachmentFunctionalFrameDesc* tcp=nullptr;
            int count=0,primary=0;
            for(const auto& f:asset.functionalFrames) if(f.frameType=="tcp") {
                ++count; if(!tcp || f.primary) tcp=&f; if(f.primary) ++primary;
            }
            if(!tcp || primary>1 || (count>1 && primary!=1)) throw std::runtime_error("Tool requires one unambiguous saved TCP; flange fallback is disabled.");
            request.tcpLinkName=mount.linkName;
            request.linkFromTcp=transform(mount.linkToMount)*transform(a.mountToAssetMount)*transform(tcp->assetMountToFrame);
        }
        request.collisionDetectorIds=json.at("detector_ids").get<std::vector<std::string>>();
        if(json.contains("collision_pair_keys")) {
            request.collisionPairKeys=json.at("collision_pair_keys").get<decltype(request.collisionPairKeys)>();
            if(request.collisionPairKeys.empty())throw std::runtime_error("Explicit collision pair selection is empty");
        }
        if(json.contains("seed_joints_rad") && !json.value("use_snapshot_seed",false)) {
            request.ik.model.seedJoints=json.at("seed_joints_rad").get<std::vector<double>>();
        } else {
            const auto* robot=runtime.robot(request.plan.robotId);
            if(!robot || !robot->instance) throw std::runtime_error("Unknown planning robot.");
            const auto& q=robot->instance->getState().q;
            for(const auto& name:request.plan.jointNames) {
                const auto found=robot->model.jointNameToIndex.find(name);
                if(found==robot->model.jointNameToIndex.end()) throw std::runtime_error("Unknown joint: "+name);
                const int index=robot->model.joints[found->second].dofIndex;
                if(index<0 || static_cast<std::size_t>(index)>=q.size()) throw std::runtime_error("Joint is not movable: "+name);
                request.ik.model.seedJoints.push_back(q[index]);
            }
        }
        if(json.contains("link_from_tcp")) request.linkFromTcp=pose(json.at("link_from_tcp"));
        const auto frame=json.value("frame",std::string("user"));
        if(frame!="world" && frame!="workpiece" && frame!="user") throw std::runtime_error("frame must be world, user or workpiece.");
        const Eigen::Isometry3d worldFromUser=userFrame(sceneDocument);
        Eigen::Isometry3d worldFromInput=Eigen::Isometry3d::Identity();
        if(frame=="user") worldFromInput=worldFromUser;
        request.frame=frame=="workpiece"?ExternalTrajectoryFrame::Workpiece:ExternalTrajectoryFrame::World;
        request.workpieceId=json.value("workpiece_id",std::string());
        if(json.contains("workpiece")) {
            const auto& part=json.at("workpiece");
            simulation_project::SceneObjectDesc object;
            object.id=part.at("id").get<std::string>(); object.name=object.id;
            auto path=std::filesystem::u8path(part.at("stl_path").get<std::string>());
            if(path.is_relative()) path=requestBasePath/path;
            object.sourcePath=path.generic_u8string();
            object.visualScale=object.collisionScale=part.at("mesh_scale_to_m").get<double>();
            if(part.contains("world_pose") && part.contains("user_pose")) throw std::runtime_error("Supply world_pose OR user_pose");
            const Eigen::Isometry3d world=part.contains("world_pose")?pose(part.at("world_pose")):
                (part.contains("user_pose")?worldFromUser*pose(part.at("user_pose")):worldFromUser);
            if(frame=="workpiece") worldFromInput=world;
            object.transform.x=world.translation().x(); object.transform.y=world.translation().y(); object.transform.z=world.translation().z();
            const auto angles=world.linear().eulerAngles(2,1,0);
            object.transform.roll=angles[2]; object.transform.pitch=angles[1]; object.transform.yaw=angles[0];
            request.workpiece=object;
        }
        if(frame=="workpiece" && !json.contains("workpiece")) {
            const auto found=std::find_if(sceneDocument.objects.begin(),sceneDocument.objects.end(),
                [&](const auto& object){return object.id==request.workpieceId;});
            if(found==sceneDocument.objects.end()) throw std::runtime_error("Trajectory workpiece frame not found.");
            worldFromInput=transform(found->transform);
        }
        const bool rankCoverage=json.value("single_point_coverage",false) && json.value("sparse_collision_only",false);
        for(const auto& point:json.at("points")) {
            if(rankCoverage)request.coverageRankingPosesWorld.push_back(worldFromInput*pose(point.contains("original_pose")?point.at("original_pose"):point));
            robottrajectory::TimedCartesianPoint p; p.time=point.at("time_s").get<double>(); p.tcpPose=pose(point);
            if(frame=="user") p.tcpPose=worldFromUser*p.tcpPose;
            const auto typeValue=point.value("point_type",Json(0));
            if(!typeValue.is_number_integer())throw std::runtime_error("Point type must be an integer");
            request.pointTypes.push_back(typeValue.get<int>());
            const auto policy=json.value("continuity_policy",std::string("source_time_velocity"));
            std::string motion;
            if(point.contains("motion")) motion=point.at("motion").get<std::string>();
            else if(policy=="geometric_no_flip") motion=typeValue.get<int>()==2?"J":"L";
            else motion=point.value("source",Json::object()).value("motion",std::string("L"))=="J"?"J":"L";
            if(motion!="J" && motion!="L") throw std::runtime_error("Invalid destination motion");
            if(point.contains("effective_motion") && point.at("effective_motion")!=motion)
                throw std::runtime_error("Stale effective_motion; regenerate motion snapshot");
            request.effectiveMotions.push_back(motion);
            if(json.value("cnt_v2_final_review",false)) {
                const auto info=point.value("source",Json::object());
                const auto termination=info.value("termination",std::string("CNT100"));
                ExternalTrajectoryEvaluationRequest::CntArrival arrival;
                arrival.fine=termination=="FINE";
                arrival.cnt=rws_native_planning::detail::optimizationCnt(point);
                arrival.joint=motion=="J";
                arrival.acc=info.value("acc_percent",100);
                arrival.speedMps=rws_native_planning::detail::cntArrivalSpeed(point);
                request.cntReviewArrivals.push_back(arrival);
            }

            Eigen::Vector3d center=p.tcpPose.translation();
            if(point.contains("transition_center_m")) {
                const auto c=point.at("transition_center_m").get<std::vector<double>>();
                if(c.size()!=3)throw std::runtime_error("Invalid transition center");
                center=Eigen::Vector3d(c[0],c[1],c[2]);
                if(frame=="user")center=worldFromUser*center;
            }
            request.transitionCenters.push_back(center);
            if(point.contains("spray")) {
                const auto& spec=point.at("spray");
                const auto target=spec.at("target_mm").get<std::vector<double>>();
                const auto axis=spec.at("axis_tool").get<std::vector<double>>();
                if(target.size()!=3 || axis.size()!=3)throw std::runtime_error("Invalid spray target/axis");
                Eigen::Vector3d t(target[0]/1000,target[1]/1000,target[2]/1000);
                if(frame=="user")t=worldFromUser*t;
                Eigen::Vector3d a(axis[0],axis[1],axis[2]);
                if(!request.sprayTargets.empty() && !a.isApprox(request.sprayAxis,1e-10))throw std::runtime_error("Mixed spray axes");
                request.sprayAxis=a;request.sprayTargets.push_back(t);
                request.sprayDistances.push_back(spec.at("distance_mm").get<double>()/1000);
                if(rankCoverage)request.pointSearchOriginalDistances.push_back(spec.value("source_distance_mm",spec.at("distance_mm").get<double>())/1000.);
            }
            request.plan.cartesianControlPoints.points.push_back(p);
        }
        if(json.contains("search_lower_rad")) request.ik.lower=json.at("search_lower_rad").get<std::vector<double>>();
        if(json.contains("search_upper_rad")) request.ik.upper=json.at("search_upper_rad").get<std::vector<double>>();
        request.ik.maxCandidatesPerPoint=json.value("ik_max_candidates_per_point",std::size_t(64));
        request.ik.seedCount=json.value("ik_seed_count",request.ik.seedCount);
        request.ik.seedOffset=json.value("ik_seed_offset",0);
        request.ik.maxIterations=json.value("ik_max_iterations",request.ik.maxIterations);
        request.continuityPolicy=json.value("continuity_policy",request.continuityPolicy);
        if(request.continuityPolicy!="source_time_velocity" && request.continuityPolicy!="geometric_no_flip")
            throw std::runtime_error("Unknown continuity_policy");
        const double noFlipLimit=1.57079632679489661923;
        request.maxJointDelta=json.value("max_joint_delta_rad",request.continuityPolicy=="geometric_no_flip" ? noFlipLimit : request.maxJointDelta);
        request.maxJointDelta=std::min(request.maxJointDelta,noFlipLimit);
        if(json.contains("max_joint_deltas_rad")) {
            const auto& limits=json.at("max_joint_deltas_rad");
            if(!limits.is_array() || limits.size()!=6)throw std::runtime_error("Expected six per-axis joint limits");
            for(std::size_t j=0;j<6;++j) {
                if(!limits[j].is_number())throw std::runtime_error("Invalid per-axis joint limit");
                const double v=limits[j].get<double>(),cap=j==5?2.26892802759262845000:noFlipLimit;
                if(!std::isfinite(v) || v<=0 || v>cap+1e-14)throw std::runtime_error("Per-axis joint limit exceeds allowed cap");
                request.maxJointDeltas.push_back(std::min(v,cap));
            }
        }
        request.validationJointStep=json.value("validation_joint_step_rad",request.validationJointStep);
        if(json.contains("validation_time_step_s") && !json.at("validation_time_step_s").is_number())
            throw std::runtime_error(u8"\u63d2\u503c\u65f6\u95f4\u6b65\u957f\u5fc5\u987b\u662f\u6709\u9650\u6b63\u6570\uff08\u79d2\uff09");
        request.validationTimeStep=json.value("validation_time_step_s",request.validationTimeStep);
        if(!std::isfinite(request.validationTimeStep) || request.validationTimeStep<=0)
            throw std::runtime_error(u8"\u63d2\u503c\u65f6\u95f4\u6b65\u957f\u5fc5\u987b\u662f\u6709\u9650\u6b63\u6570\uff08\u79d2\uff09");
        request.directPoseScoring=rws_native_planning::detail::usesDirectPoseScoring(json);
        request.minimumClearance=json.value("minimum_clearance_m",request.minimumClearance);
        request.minimumClearanceEnabled=json.value("minimum_clearance_enabled",request.minimumClearance>0);
        request.retainClearanceFallback=json.value("retain_clearance_fallback",false);
        if(json.contains("clearance_fallback_floor_m")) {
            const double floor=json.at("clearance_fallback_floor_m").get<double>();
            if(!std::isfinite(floor) || floor<0.)throw std::runtime_error("Invalid clearance fallback floor");
            request.clearanceFallbackFloor=floor;
        }
        if(!request.minimumClearanceEnabled)request.minimumClearance=0;
        request.minimumSingularValue=json.value("minimum_singular_value",request.minimumSingularValue);
        request.jacobianLengthScale=json.value("jacobian_length_scale_m",request.jacobianLengthScale);
        request.maximumTcpPositionDeviation=json.value("max_tcp_position_deviation_m",request.maximumTcpPositionDeviation);
        request.maximumTcpOrientationDeviation=json.value("max_tcp_orientation_deviation_rad",request.maximumTcpOrientationDeviation);
        if(json.contains("max_joint_velocities_rad_s")) request.maxJointVelocities=json.at("max_joint_velocities_rad_s").get<std::vector<double>>();
        // Optional fresh detector for externally supplied workpiece, explicit robot links.
        auto document=sceneDocument;
        if(json.contains("workpiece_collision_links")) {
            if(!request.workpiece) throw std::runtime_error("Fresh workpiece detector requires workpiece input.");
            const auto links=json.at("workpiece_collision_links").get<std::vector<std::string>>();
            if(links.empty()) throw std::runtime_error("workpiece_collision_links cannot be empty.");
            const auto id=json.at("workpiece_detector_id").get<std::string>();
            if(id.empty()) throw std::runtime_error("workpiece_detector_id cannot be empty.");
            for(const auto& d:document.collision.detectors) if(d.id==id) throw std::runtime_error("Workpiece detector id already exists.");
            simulation_project::CollisionSelectionSetDesc a,b; a.id=id+"_A"; b.id=id+"_B";
            for(const auto& set:document.collision.selectionSets) if(set.id==a.id || set.id==b.id) throw std::runtime_error("Selection set id already exists.");
            const auto* robot=runtime.robot(request.plan.robotId);
            if(!robot) throw std::runtime_error("Unknown robot.");
            for(const auto& link:links) {
                if(robot->model.linkNameToIndex.count(link)==0) throw std::runtime_error("Unknown collision link: "+link);
                simulation_project::CollisionSelectionSetMemberDesc m; m.robotId=request.plan.robotId; m.linkName=link; a.members.push_back(m);
            }
            simulation_project::CollisionSelectionSetMemberDesc m; m.objectId=request.workpiece->id; b.members.push_back(m);
            document.collision.selectionSets.push_back(a); document.collision.selectionSets.push_back(b);
            simulation_project::CollisionDetectorDesc d; d.id=id; d.type="SelectedObjects"; d.queryPolicy="BetweenSets";
            d.selectionSetAId=a.id; d.selectionSetBId=b.id; document.collision.detectors.push_back(d);
            if(std::find(request.collisionDetectorIds.begin(),request.collisionDetectorIds.end(),id)==request.collisionDetectorIds.end()) request.collisionDetectorIds.push_back(id);
        }

        request.cancelled=cancelled; request.progress=progress;
        if(json.contains("joint_weights")) request.jointWeights=json.at("joint_weights").get<std::vector<double>>();
        request.controlPointsOnly=json.value("control_points_only",false);
        request.interiorPathPolicy=json.value("interior_path_policy",request.interiorPathPolicy);
        if(request.interiorPathPolicy!="surface_required" && request.interiorPathPolicy!="endpoint_defined_v1")
            throw std::runtime_error("Unknown interior_path_policy");
        if(request.controlPointsOnly && request.interiorPathPolicy!="surface_required")
            throw std::runtime_error("Endpoint-defined policy requires a separate dense request");
        request.independentPointsOnly=json.value("independent_points_only",false);
        request.streamingPointCoverage=json.value("streaming_point_coverage",false);
        if(request.independentPointsOnly && (!request.controlPointsOnly || json.contains("validate_joint_points")))
            throw std::runtime_error("Independent point batches cannot interpolate or replay a complete path.");
        request.returnCandidates=json.value("return_candidates",true);
        request.ik.cachedCandidatesOnly=json.value("ik_cached_candidates_only",false);
        const bool compactGpu=json.value("gpu_compact_candidates",false);
        if(compactGpu && !request.ik.cachedCandidatesOnly)throw std::runtime_error("GPU compact feedback requires GPU-only candidate validation");
        if(request.ik.cachedCandidatesOnly && (!request.independentPointsOnly || !request.returnCandidates || json.value("optimize_avoidance",false)))
            throw std::runtime_error("Cached-only IK is independent proposal validation, never path acceptance.");
        if(json.contains("cached_ik_candidates"))
            request.ik.cachedCandidates=json.at("cached_ik_candidates").get<std::vector<std::vector<std::vector<double>>>>();
        if(json.contains("preferred_ik_joints"))
            request.ik.preferredJoints=json.at("preferred_ik_joints").get<std::vector<std::vector<double>>>();
        if(json.contains("ik_expand_branch_points")) {
            request.ik.branchExpansionPoints=json.at("ik_expand_branch_points").get<std::vector<std::size_t>>();
            for(auto index:request.ik.branchExpansionPoints)
                if(index>=request.plan.cartesianControlPoints.points.size())throw std::runtime_error("Invalid branch expansion point");
        }
        if(json.contains("ik_neighbour_seeds"))
            request.ik.neighbourSeeds=json.at("ik_neighbour_seeds").get<std::vector<std::vector<std::vector<double>>>>();
        if(json.contains("controller_rejected_joints")) {
            request.controllerRejectedJoints=json.at("controller_rejected_joints").get<std::vector<std::vector<double>>>();
            for(const auto& q:request.controllerRejectedJoints) {
                if(q.size()!=request.plan.jointNames.size() || !std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);}))
                    throw std::runtime_error("Invalid controller-rejected joint configuration");
            }
        }
        if(json.contains("controller_collision_joints"))
            request.controllerCollisionJoints=json.at("controller_collision_joints").get<std::vector<std::vector<double>>>();
        if(json.contains("controller_rejected_edges"))
            request.controllerRejectedEdges=json.at("controller_rejected_edges").get<std::vector<std::vector<std::vector<double>>>>();
        const auto validExternalJoints=[&](const auto& q){return q.size()==request.plan.jointNames.size() && std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);});};
        for(const auto& q:request.controllerCollisionJoints)
            if(!validExternalJoints(q))throw std::runtime_error("Invalid controller collision joints");
        for(const auto& edge:request.controllerRejectedEdges)
            if(edge.size()!=2 || !validExternalJoints(edge[0]) || !validExternalJoints(edge[1]))throw std::runtime_error("Invalid controller rejected edge");
        request.transitionSearchRadius=json.value("transition_search_radius_mm",300.0)/1000;
        if(json.contains("transition_axis_ranges_mm")) {
            const auto values=json.at("transition_axis_ranges_mm").get<std::vector<double>>();
            if(values.size()!=3)throw std::runtime_error("Transition box requires three ranges");
            for(int i=0;i<3;++i)request.transitionAxisRanges[i]=values[i]/1000;
            for(const auto& q:json.at("transition_reference_quaternions")) {
                const auto v=q.get<std::vector<double>>();
                if(v.size()!=4)throw std::runtime_error("Invalid transition reference rotation");
                Eigen::Quaterniond reference(v[3],v[0],v[1],v[2]);
                // User poses/centres were normalized to world above; reference axes
                // must undergo the identical rotation, without translation.
                if(frame=="user")reference=Eigen::Quaterniond(worldFromUser.linear())*reference;
                request.transitionReferenceRotations.push_back(reference);
            }
        }
        request.transitionSearchMaxAngleDeg=json.value("transition_search_max_angle_deg",90.0);
        if(json.contains("point_search_source_indices"))request.pointSearchSourceIndices=json.at("point_search_source_indices").get<std::vector<std::size_t>>();
        if(json.contains("point_search_previous_joints"))request.pointSearchPreviousJoints=json.at("point_search_previous_joints").get<std::vector<std::vector<double>>>();
        request.pointSearchAttempts=json.value("point_search_iterations",json.value("point_search_attempts",0));
        request.pointSearchBatchSize=json.value("point_search_batch_size",64);
        request.pointSearchOuterRound=json.value("point_search_outer_round",1);
        request.requiredFanucConfiguration=json.value("required_fanuc_configuration",std::string());
        request.collisionPreferredConfiguration=json.value("collision_preferred_configuration",std::string());
        request.collisionConfigurationReferenceJoints=json.value("collision_configuration_reference_joints",std::vector<double>{});
        if(!request.collisionConfigurationReferenceJoints.empty()) {
            if(request.collisionConfigurationReferenceJoints.size()!=request.plan.jointNames.size())throw std::runtime_error("Invalid collision configuration reference dimension");
            for(double q:request.collisionConfigurationReferenceJoints)if(!std::isfinite(q))throw std::runtime_error("Nonfinite collision configuration reference");
        }
        request.pointSearchRefineFeasible=json.value("point_search_refine_feasible",false);
        if(json.contains("point_search_initial_seeds"))request.pointSearchInitialSeeds=json.at("point_search_initial_seeds").get<std::vector<std::vector<std::vector<double>>>>();
        request.transitionPositionUnbounded=json.value("transition_position_unbounded",false);
        if(json.contains("point_search_original_distances_m"))request.pointSearchOriginalDistances=json.at("point_search_original_distances_m").get<std::vector<double>>();
        if(json.contains("point_search_attempt_limits"))request.pointSearchAttemptLimits=json.at("point_search_attempt_limits").get<std::vector<int>>();
        request.pointSearchSequence=json.value("point_search_sequence",0);
        request.pointSearchPopulationStrategy=json.value("point_search_population_strategy",1);
        request.pointSearchStartStrategy=json.value("point_search_start_strategy",1);
        request.pointSearchSeconds=json.value("point_search_seconds",3.0);
        request.pointSearchMaxAngleDeg=json.value("point_search_max_angle_deg",30.0);
        request.pointSearchAngleStepDeg=json.value("point_search_step_angle_deg",3.0);
        request.pointSearchDistanceStepMm=json.value("point_search_step_distance_mm",3.0);
        request.pointSearchRollStepDeg=json.value("point_search_roll_step_deg",0.0);
        request.pointSearchRollHalfRangeDeg=json.value("point_search_roll_half_range_deg",65.0);
        request.pointSearchEvolutionRounds=json.value("point_search_evolution_rounds",8);
        request.singlePointCoverage=json.value("single_point_coverage",false);
        if(json.contains("point_search_maximum_clearances_m"))
            request.pointSearchMaximumClearances=json.at("point_search_maximum_clearances_m").get<std::vector<double>>();
        request.collisionEndpointCoverageOnly=json.value("collision_endpoint_coverage_only",false);
        request.compactTransport=json.value("compact_transport",false);
        request.nativeIntervalScan=json.value("native_interval_scan",false);
        if(!request.cntReviewArrivals.empty() && (!request.nativeIntervalScan ||
            !request.nativeGpuIk || request.minimumClearanceEnabled || request.minimumClearance>0.))
            throw std::runtime_error("CNTv2 final review requires a native CUDA interval scan with collision-only clearance");
        request.deriveInterpolatedSprayTargets=json.value("derive_interpolated_spray_targets",false);
        request.intervalSpacing=json.value("interval_spacing_m",request.intervalSpacing);
        if(json.contains("interval_trial_starts")) {
            if(!request.nativeIntervalScan || !json.value("candidate_pool_retry_trial_batch",false))
                throw std::invalid_argument("Trial boundaries require a native candidate-pool interval scan");
            request.intervalTrialStarts=json.at("interval_trial_starts").get<std::vector<std::size_t>>();
        }
        request.intervalIkSeedCount=json.value("interval_ik_seed_count",2);
        if(request.intervalIkSeedCount<2 || request.intervalIkSeedCount>64)
            throw std::runtime_error("interval_ik_seed_count must be in [2,64]");
        if(request.nativeIntervalScan && (!std::isfinite(request.intervalSpacing) || request.intervalSpacing<=0.0 || request.intervalSpacing>0.1))
            throw std::runtime_error("Invalid native interval spacing.");
        request.collisionEndpointCoverage=json.value("collision_endpoint_coverage",false);
        request.collisionEndpointBatchSize=json.value("collision_endpoint_batch_size",request.collisionEndpointBatchSize);
        if(request.collisionEndpointBatchSize==0 || request.collisionEndpointBatchSize>50000)
            throw std::runtime_error("Invalid collision endpoint batch size.");
        if(request.collisionEndpointCoverage) {
            if(json.contains("collision_endpoint_indices"))
                request.collisionEndpointIndices=json.at("collision_endpoint_indices").get<std::vector<std::size_t>>();
            if(json.contains("collision_endpoint_segments")) {
                for(const auto& s:json.at("collision_endpoint_segments")) {
                    if(!s.is_array() || s.size()!=2) throw std::runtime_error("Invalid collision endpoint segment");
                    request.collisionEndpointSegments.emplace_back(s[0].get<std::size_t>(),s[1].get<std::size_t>());
                }
            }
            if(json.contains("collision_interval_report")) {
                auto p=std::filesystem::u8path(json.at("collision_interval_report").get<std::string>());
                if(p.is_relative()) p=requestBasePath/p;
                std::ifstream in(p);
                if(!in) throw std::runtime_error("Cannot read collision interval report: "+p.u8string());
                const Json prior=Json::parse(std::string((std::istreambuf_iterator<char>(in)),{}));
                if(prior.contains("collision_ranges")) for(const auto& r:prior.at("collision_ranges")) {
                    const auto edge=r.at("edge_index").get<std::size_t>();
                    request.collisionEndpointSegments.emplace_back(edge,edge+1);
                }
                if(prior.contains("segments")) for(const auto& s:prior.at("segments")) if(s.value("status","")=="collision") {
                    request.collisionEndpointSegments.emplace_back(s.at("start_point").get<std::size_t>(),s.at("end_point").get<std::size_t>());
                }
            }
            for(const auto& s:request.collisionEndpointSegments) { request.collisionEndpointIndices.push_back(s.first); request.collisionEndpointIndices.push_back(s.second); }
            std::sort(request.collisionEndpointIndices.begin(),request.collisionEndpointIndices.end());
            request.collisionEndpointIndices.erase(std::unique(request.collisionEndpointIndices.begin(),request.collisionEndpointIndices.end()),request.collisionEndpointIndices.end());
            if(request.collisionEndpointIndices.empty()) throw std::runtime_error("Collision endpoint coverage requires collision segments or endpoint indices.");
        }
        if(json.contains("point_search_min_distances_m"))request.pointSearchMinDistances=json.at("point_search_min_distances_m").get<std::vector<double>>();
        if(json.contains("point_search_max_distances_m"))request.pointSearchMaxDistances=json.at("point_search_max_distances_m").get<std::vector<double>>();
        if(json.contains("point_search_reference_delta"))for(const auto& q:json.at("point_search_reference_delta")) {
            if(q.size()!=4)throw std::runtime_error("Invalid point search reference quaternion");
            request.pointSearchReferenceDelta.emplace_back(q[3].get<double>(),q[0].get<double>(),q[1].get<double>(),q[2].get<double>());
        }
        request.flangeSafetyConeHalfAngleDeg=json.value("flange_safety_cone_half_angle_deg",10.0);
        if(json.contains("flange_safety_cone_axes")) {
            for(const auto& axis:json.at("flange_safety_cone_axes")) {
                const auto values=axis.get<std::vector<double>>();
                if(values.size()!=3)throw std::runtime_error("Invalid flange safety-cone axis");
                request.flangeSafetyConeAxes.emplace_back(values[0],values[1],values[2]);
            }
        }
        request.continuousPathCount=json.value("continuous_path_count",std::size_t(3));
        request.optimizeAvoidance=json.value("optimize_avoidance",false);
        request.sparseCollisionOnly=json.value("sparse_collision_only",false);
        if(request.ik.cachedCandidatesOnly && (request.pointSearchAttempts || json.value("turn_planning_complete_input",false)))
            throw std::runtime_error("GPU cache-only proposals cannot request CPU search or turn planning.");
        if(request.sparseCollisionOnly && !(json.contains("interior_probe_anchors") || (request.controlPointsOnly && request.independentPointsOnly && request.returnCandidates && !request.optimizeAvoidance && !json.contains("validate_joint_points"))))
            throw std::runtime_error("Collision-only mode is restricted to sparse anchors or independent candidate queries.");
        if(json.contains("interior_probe_anchors")) {
            if(request.controlPointsOnly || request.independentPointsOnly || request.optimizeAvoidance || json.contains("validate_joint_points") || request.interiorPathPolicy!="endpoint_defined_v1")
                throw std::runtime_error("Interior probe requires a separate endpoint-defined request.");
            request.interiorTranslationStep=json.value("interior_translation_step_m",0.006);
            request.interiorRotationStep=json.value("interior_rotation_step_rad",0.017453292519943295);
            if(!std::isfinite(request.interiorTranslationStep) || request.interiorTranslationStep<=0 || request.interiorTranslationStep>0.006 ||
               !std::isfinite(request.interiorRotationStep) || request.interiorRotationStep<=0 || request.interiorRotationStep>0.017453292519943296)
                throw std::runtime_error("Invalid interior spatial sampling steps.");
            for(const auto& p:json.at("interior_probe_anchors")) {
                decltype(request.interiorProbeAnchors.points)::value_type point;
                point.time=p.at("time_s").get<double>();point.q=p.at("q_rad").get<std::vector<double>>();
                request.interiorProbeAnchors.points.push_back(point);
            }
            if(request.interiorProbeAnchors.points.size()!=request.plan.cartesianControlPoints.points.size())
                throw std::runtime_error("Interior probe requires one exact joint anchor per control.");
        }
        if(json.contains("validate_joint_points")) {
            if(request.optimizeAvoidance) throw std::runtime_error("Validation cannot optimize or replace the supplied path.");
            for(const auto& p:json.at("validate_joint_points")) {
                decltype(request.verificationTrajectory.points)::value_type point;
                point.time=p.at("time_s").get<double>(); point.q=p.at("q_rad").get<std::vector<double>>();
                request.verificationTrajectory.points.push_back(point);
            }
            if(request.verificationTrajectory.points.empty()) throw std::runtime_error("Validation path cannot be empty.");
        }
        request.optimizationIterations=json.value("optimization_iterations",3);
        request.optimizationSeedPaths=json.value("optimization_seed_paths",std::size_t(3));
        WorkpiecePoseSearchOptions search;
        const auto vector3=[](const Json& value) -> Eigen::Vector3d {
            const auto values=value.get<std::vector<double>>();
            if(values.size()!=3) throw std::runtime_error("Expected vector with three values.");
            return Eigen::Vector3d(values[0],values[1],values[2]);
        };
        if(json.contains("pose_search")) {
            const auto& p=json.at("pose_search");
            search.enabled=p.value("enabled",true);
            if(search.enabled) {
                search.lowerPosition=vector3(p.at("lower_position_m"));
                search.upperPosition=vector3(p.at("upper_position_m"));
                search.lowerRpy=vector3(p.at("lower_rpy_rad"));
                search.upperRpy=vector3(p.at("upper_rpy_rad"));
                search.maxCandidates=p.value("max_candidates",search.maxCandidates);
                search.maxDurationSeconds=p.value("max_duration_s",search.maxDurationSeconds);
                search.requireYVertical=p.value("require_y_vertical",true);
                search.axisToleranceRad=p.value("axis_tolerance_rad",search.axisToleranceRad);
                if(p.contains("ground_normal_world")) search.groundNormalWorld=vector3(p.at("ground_normal_world"));
                if(p.contains("workpiece_from_constraint_frame")) search.workpieceFromConstraintFrame=pose(p.at("workpiece_from_constraint_frame"));
            }
        }
        const auto planned=ProjectExternalWorkpiecePlanner::plan(document,projectBasePath,request,search);
        const auto& result=planned.evaluation;
        if(request.collisionEndpointCoverage && !result.nativeIntervalScanJson.empty()) {
            report=Json::parse(result.nativeIntervalScanJson);
            report["native_gpu_ik_enabled"]=request.nativeGpuIk;
            report["native_gpu_ik_contract_version"]=1;
            report["diagnostics"]=Json::array();
            for(const auto& diagnostic:result.diagnostics)
                report["diagnostics"].push_back({{"code",diagnostic.code},{"message",diagnostic.message}});
            return report.dump();
        }
        if(request.nativeIntervalScan && !result.nativeIntervalScanJson.empty()) {
            report=Json::parse(result.nativeIntervalScanJson);
            report["success"]=result.success;
            report["cancelled"]=result.cancelled;
            report["native_interval_scan"]=true;
            if(request.cntReviewArrivals.empty())report["interval_spacing_m"]=request.intervalSpacing;
            report["native_gpu_ik_enabled"]=request.nativeGpuIk;
            report["native_gpu_ik_contract_version"]=1;
            report["native_evaluator_success"]=result.success;
            report["safe_candidate_counts"]=result.safeCandidateCounts;
            report["safe_theta_histogram"]=result.safeThetaHistogram;
            report["safe_phi_histogram"]=result.safePhiHistogram;
            report["safe_distance_histogram"]=result.safeDistanceHistogram;
            report["safe_clearance_histogram"]=result.safeClearanceHistogram;
            report["safe_roll_histogram"]=result.safeRollHistogram;
            report["diagnostics"]=Json::array();
            for(const auto& diagnostic:result.diagnostics)
                report["diagnostics"].push_back({{"code",diagnostic.code},{"message",diagnostic.message}});
            return report.dump();
        }
        report={{"success",result.success},{"cancelled",result.cancelled},{"retry_workpiece_pose",result.retryWorkpiecePose},
            {"candidate_counts",result.candidateCounts},{"safe_candidate_counts",result.safeCandidateCounts},{"rejected_states",result.rejectedStates},{"rejected_edges",result.rejectedEdges},
            {"joint_names",request.plan.jointNames},{"diagnostics",Json::array()},{"joint_points",Json::array()},
            {"validation_scope",request.controlPointsOnly?"original_control_points_only; interiors_unknown; not_controller_execution_certificate":"sampled_geometry_and_kinematics; not_controller_execution_certificate"}};
        report["native_fk_pose_schema"]=1;
        report["safe_theta_histogram"]=result.safeThetaHistogram;
        report["safe_phi_histogram"]=result.safePhiHistogram;
        report["safe_distance_histogram"]=result.safeDistanceHistogram;
        report["safe_clearance_histogram"]=result.safeClearanceHistogram;
        report["safe_roll_histogram"]=result.safeRollHistogram;
        report["native_fk_pose_source"]="native_robot_model_fk";
        report["native_fk_pose_frame"]=frame;
        report["interior_probe_version"]=1;
        report["interior_probe_applied"]=!request.interiorProbeAnchors.points.empty();
        report["sparse_collision_only"]=request.sparseCollisionOnly;
        report["interior_probe_reports"]=Json::array();
        for(const auto& row:result.interiorProbeReports)report["interior_probe_reports"].push_back(Json::parse(row));
        report["effective_motions"]=request.effectiveMotions;
        report["turn_plan"]={{"selected",result.turnPlan.success},{"message",result.turnPlan.message},
            {"preview_points",result.turnPlan.previewPoints},{"preview_solve_attempts",result.turnPlan.previewSolveAttempts},{"preview_seconds",result.turnPlan.previewSeconds},
            {"minimum_limit_margin_rad",result.turnPlan.minimumMargin},{"maximum_joint_jump_rad",result.turnPlan.maximumJump},
            {"conflict_begin",result.turnPlan.conflictBegin},{"conflict_end",result.turnPlan.conflictEnd},{"conflict_joint",result.turnPlan.conflictJoint},
            {"scope","kinematic_hint_only; collision_and_full_path_acceptance_required"}};
        if(!request.controlPointsOnly) report["validation_time_step_s"]=result.validationTimeStep;
        report["interior_path_capabilities"]={"endpoint_defined_v1"};
        report["interior_path_policy_applied"]=result.interiorPathPolicy;
        if(result.interiorPathPolicy=="endpoint_defined_v1")
            report["spray_path_basis"]="endpoint_defined_target_and_distance; not_measured_surface; sampled_only; CNT_unverified";
        report["motion_policy_version"]="destination-motion-v1";
        for(const auto& d:result.diagnostics) report["diagnostics"].push_back({{"code",d.code},{"message",d.message}});
        report["ignore_joint_limits"]=request.ignoreJointLimits;
        report["joint_limit_policy"]=request.ignoreJointLimits?"record_only_collision_screening":"enforced";
        Json physicalLimits=Json::array();
        for(const auto& d:result.diagnostics)if(d.code=="joint_limits_ignored_collision_screening_v1")
            physicalLimits=Json::parse(d.message).at("physical_limits");
        const auto poseJson=[&](const Eigen::Isometry3d& worldPose) {
            const auto local=worldFromInput.inverse()*worldPose;
            const Eigen::Quaterniond rotation(local.linear());
            return Json{{"position_m",{local.translation().x(),local.translation().y(),local.translation().z()}},
                {"quaternion_xyzw",{rotation.x(),rotation.y(),rotation.z(),rotation.w()}}};
        };
        for(std::size_t i=0;i<result.plan.trajectory.points.size();++i) {
            const auto& p=result.plan.trajectory.points[i];
            Json row={{"time_s",p.time},{"q_rad",p.q}};
            if(i<result.jointPointTcpPoses.size() && result.jointPointTcpPoses[i].matrix().allFinite()) {
                row["native_fk_tcp_pose"]=poseJson(result.jointPointTcpPoses[i]);
                row["native_fk_pose_schema"]=1;
                row["native_fk_pose_source"]="native_robot_model_fk";
                row["native_fk_pose_frame"]=frame;
            }
            report["joint_points"].push_back(std::move(row));
        }

        report["point_search_reports"]=Json::array();
        for(const auto& search:result.pointSearchReports) {
            auto item=Json::parse(search);
            if(request.compactTransport) {
                // Search history/trials stay native.  Python only needs the
                // accepted pose summary and counters for scheduling.
                static const char* keys[]={"point_index","attempts","iterations_completed","iteration_budget","batch_size","candidate_checks","candidates_proposed","best_distance_m","spray_distance_mm","outer_round","strategy","solved","stop_reason","distance_plateau","orientation_delta_xyzw","position_delta_tcp_m","best_reason","improvements"};
                Json compact=Json::object();
                for(const auto* key:keys)if(item.contains(key))compact[key]=item[key];
                item=std::move(compact);
            }
            report["point_search_reports"].push_back(std::move(item));
        }
        report["independent_points_only"]=request.independentPointsOnly;
        report["ik_cached_candidates_only"]=request.ik.cachedCandidatesOnly;
        report["gpu_compact_candidates"]=compactGpu;
        report["controller_feedback_version"]=1;
        report["collision_clearance_policy"]={{"version",1},{"enabled",request.minimumClearanceEnabled},{"minimum_m",request.minimumClearance},{"comparison","strictly_greater"}};
        if(request.independentPointsOnly)report["validation_scope"]="independent_points_only; connectivity_and_interiors_unknown";
        report["control_points_only"]=request.controlPointsOnly;
        report["native_gpu_ik_enabled"]=request.nativeGpuIk;
        report["native_gpu_ik_contract_version"]=1;
        report["continuity_policy"]=request.continuityPolicy;
        report["continuity_policy_version"]=1;
        report["execution_timing_verified"]=false;
        report["interiors_checked"]=!request.controlPointsOnly && result.success;
        report["tool_attachment_id"]=selectedTool;
        const Eigen::Quaterniond tcpRotation(request.linkFromTcp.linear());
        report["tcp"]={{"link",request.tcpLinkName},{"position_m",{request.linkFromTcp.translation().x(),request.linkFromTcp.translation().y(),request.linkFromTcp.translation().z()}},
            {"quaternion_xyzw",{tcpRotation.x(),tcpRotation.y(),tcpRotation.z(),tcpRotation.w()}}};
        if(request.singlePointCoverage && request.sparseCollisionOnly)
            report["candidate_selection_policy"]=rws_native_planning::detail::collisionPoseSelectionDescription(request.minimumClearance,request.directPoseScoring);
        report["candidate_layers"]=Json::array();
        for(std::size_t i=0;i<result.candidateLayers.size();++i) {
            const auto& layer=result.candidateLayers[i];
            Json item={{"point_index",layer.pointIndex},{"time_s",layer.time},{"truncated",layer.truncated},{"ik_seed_attempts",layer.seedAttempts},{"message",layer.message},{"candidates",Json::array()},
                {"native_fk_pose_schema",1},{"native_fk_pose_source","native_robot_model_fk"},{"native_fk_pose_frame",frame}};
            bool keptRejected=false;
            item["native_checked_candidates"]=layer.candidates.size();
            item["ik_valid_candidates"]=0;
            if(i<result.candidateIkValid.size())for(bool valid:result.candidateIkValid[i])
                if(valid)item["ik_valid_candidates"]=item["ik_valid_candidates"].get<std::size_t>()+1;
            item["rejection_counts"]=Json::object();
            std::size_t compactSelected=0;
            if(request.compactTransport && !layer.candidates.empty()) {
                for(std::size_t j=0;j<layer.candidates.size();++j) {
                    const bool checked=i<result.candidateRejections.size() && j<result.candidateRejections[i].size();
                    if(checked && result.candidateRejections[i][j].empty()) { compactSelected=j; break; }
                }
            }
            for(std::size_t j=0;j<layer.candidates.size();++j) {
                const auto& c=layer.candidates[j];
                const bool checked=i<result.candidateRejections.size() && j<result.candidateRejections[i].size();
                const auto reason=checked?result.candidateRejections[i][j]:std::string("not_checked");
                if(request.compactTransport && j!=compactSelected) {
                    if(!reason.empty()) {
                        auto& number=item["rejection_counts"][reason];number=number.is_null()?1:number.get<int>()+1;
                    }
                    continue;
                }
                if(!reason.empty()) {
                    auto& number=item["rejection_counts"][reason];number=number.is_null()?1:number.get<int>()+1;
                    if((compactGpu || request.compactTransport) && keptRejected)continue;
                    keptRejected=true;
                }
                const double distance=i<result.candidateDistances.size() && j<result.candidateDistances[i].size()?result.candidateDistances[i][j]:std::numeric_limits<double>::quiet_NaN();
                Json candidate={{"q_rad",c.joints},{"turns",c.turns},{"position_error_m",c.positionError},
                    {"orientation_error_rad",c.orientationError},{"ik_valid",i<result.candidateIkValid.size() && j<result.candidateIkValid[i].size() && result.candidateIkValid[i][j]},{"min_distance_m",std::isfinite(distance)?Json(distance):Json(nullptr)},{"valid",checked && reason.empty()},{"rejection",reason},
                    {"configuration",{{"available",c.configuration.available},{"shoulder",c.configuration.shoulder},{"elbow",c.configuration.elbow},{"wrist",c.configuration.wrist}}}};
                if(std::isfinite(c.sampledSprayDistanceM))candidate["sampled_spray_distance_mm"]=1000.*c.sampledSprayDistanceM;
                if(request.ignoreJointLimits) {
                    candidate["joint_limit_violations"]=Json::array();
                    for(std::size_t axis=0;axis<c.joints.size() && axis<physicalLimits.size();++axis) {
                        const double lower=physicalLimits[axis].at("lower_rad"),upper=physicalLimits[axis].at("upper_rad");
                        if(c.joints[axis]<lower || c.joints[axis]>upper)
                            candidate["joint_limit_violations"].push_back({{"joint",request.plan.jointNames[axis]},
                                {"q_rad",c.joints[axis]},{"lower_rad",lower},{"upper_rad",upper}});
                    }
                }
                const Eigen::Map<const Eigen::Matrix<double,4,4,Eigen::ColMajor>,Eigen::Unaligned> candidateMatrix(c.tcpPoseMatrix.data());
                if(c.tcpPoseValid && candidateMatrix.allFinite()) {
                    Eigen::Isometry3d candidatePose=Eigen::Isometry3d::Identity();
                    candidatePose.matrix()=candidateMatrix;
                    candidate["native_fk_tcp_pose"]=poseJson(candidatePose);
                    candidate["native_fk_pose_schema"]=1;
                    candidate["native_fk_pose_source"]="native_robot_model_fk";
                    candidate["native_fk_pose_frame"]=frame;
                }
                item["candidates"].push_back(std::move(candidate));
            }
            report["candidate_layers"].push_back(item);
        }
        report["continuous_paths"]=Json::array();
        for(const auto& p:result.continuousPaths) report["continuous_paths"].push_back({{"cost",p.cost},{"selections",p.selections}});
        const auto workpiecePoseJson=[](const simulation_project::TransformDesc& p) {
            return Json{{"position_m",{p.x,p.y,p.z}},{"rpy_rad",{p.roll,p.pitch,p.yaw}}};
        };
        report["timed_out"]=planned.timedOut;
        report["pose_attempts"]=Json::array();
        report["poses_rejected_by_constraints"]=planned.rejectedByConstraints;
        for(const auto& a:planned.attempts) report["pose_attempts"].push_back({{"pose",workpiecePoseJson(a.pose)},{"success",a.success},{"message",a.message}});
        if(planned.selectedWorkpiecePose) report["selected_workpiece_pose"]=workpiecePoseJson(*planned.selectedWorkpiecePose);

    } catch(const std::exception& e) {
        if(candidateCache){std::lock_guard<std::mutex> lock(candidateCache->mutex);candidateCache->passed.clear();candidateCache->context.clear();}
        report={{"success",false},{"cancelled",cancelled && cancelled()},{"retry_workpiece_pose",false},{"error",e.what()}};
    }
    if(probeScope) {
        auto& probe=*activeProbe;auto& probeContext=*activeContext;
        if(report.contains("error") || report.value("cancelled",false) || report.value("timed_out",false)) {
            probe=local_search_probe::Context{};probeContext.clear();
        } else {
            report["local_search_probe"]={{"version",1},{"partial",probe.early},
                {"hits",probe.hits},{"checks",probe.checks},{"samples",probe.samples}};
            if(probe.early)report["local_search_probe"]["witness"]={{"time_s",probe.time},
                {"q_rad",probe.q},{"reason",probe.reason},{"edge",probe.edge}};
        }
    }
    return report.dump();
}

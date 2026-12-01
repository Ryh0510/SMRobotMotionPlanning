#pragma once
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <functional>
#include <map>
#include <set>
#include <cmath>
#include <algorithm>
#include <limits>
#include <vector>
#include <utility>
#include "CandidateSafetyStatus.h"
#include "ClearanceRepairPolicy.h"
#include "IntervalSearchPolicy.h"
#include "NativeHelperPointRetry.h"
#include "SinglePointSearchPolicy.h"
#include "SinglePointSeedGrid.h"
#include "CollisionPoseSelection.h"
#include "CandidatePosePool.h"
#include "CollisionWorkflowPayload.h"
#include "CollisionSprayGeometry.h"
#include "NativeCandidatePoolRetry.h"
#include "NativeCntPairRetry.h"

// Geometry, sampling and search stay native. Each evaluator call executes the
// production CUDA IK/FK and private-scene OpenMP BVH paths.
template<class Evaluate, class Publish, class Checkpoint>
nlohmann::json runNativeCollisionWorkflow(nlohmann::json request, Evaluate evaluate,
    Publish publish, Checkpoint checkpoint, std::function<bool()> cancelled)
{
    using J=nlohmann::json;
    using namespace rws_native_planning::detail;
    const auto vec=[](const J& a){return Eigen::Vector3d(a.at(0).template get<double>(),a.at(1).template get<double>(),a.at(2).template get<double>());};
    const auto quat=[](const J& a){return Eigen::Quaterniond(a.at(3).template get<double>(),a.at(0).template get<double>(),a.at(1).template get<double>(),a.at(2).template get<double>()).normalized();};
    const auto xyz=[](const Eigen::Vector3d& v){return J::array({v.x(),v.y(),v.z()});};
    request.erase("collision_workflow");
    request.erase("repair_collision_intervals");
    request.erase("required_fanuc_configuration"); // Main configuration is a soft preference in this workflow.
    request["native_gpu_ik"]=true;
    request["ignore_joint_limits"]=request.value("ignore_joint_limits",true);
    request["control_points_only"]=true;
    request["independent_points_only"]=true;
    request["sparse_collision_only"]=true;
    request["return_candidates"]=true;
    request["optimize_avoidance"]=false;
    request["point_search_attempts"]=0;
    request["point_search_iterations"]=0;
    request["interior_path_policy"]="surface_required";
    request["ik_cached_candidates_only"]=false;
    request["turn_planning_complete_input"]=false;
    request["single_point_coverage"]=false;
    request["streaming_point_coverage"]=false;
    const bool directScoring=rws_native_planning::detail::usesDirectPoseScoring(request);
    const auto selectionPolicy=rws_native_planning::detail::poseSelectionPolicy(directScoring);
    const bool clearanceEnabled=request.value("minimum_clearance_enabled",false);
    const double minimumClearance=clearanceEnabled?request.value("minimum_clearance_m",0.):0.;
    if(!std::isfinite(minimumClearance) || minimumClearance<0)throw std::runtime_error("Invalid minimum collision distance");
    request["minimum_clearance_m"]=minimumClearance;
    request["retain_clearance_fallback"]=true;
    request.erase("clearance_fallback_floor_m");
    request["collision_candidate_selection_policy"]=selectionPolicy;
    request["interval_spacing_m"]=.001;
    request["derive_interpolated_spray_targets"]=true;
    for(const auto* key:{"validate_joint_points","point_search_initial_seeds","point_search_previous_joints",
        "point_search_next_joints","point_search_source_indices","point_search_original_distances_m",
        "point_search_min_distances_m","point_search_max_distances_m","transition_centers","transition_axis_ranges_mm",
        "transition_reference_quaternions","point_search_reference_delta","point_search_attempt_limits",
        "cached_ik_candidates","gpu_compact_candidates","preferred_ik_joints","ik_neighbour_seeds","ik_expand_branch_points"})request.erase(key);
    if(!request.contains("points") || request["points"].empty())throw std::runtime_error("Collision workflow requires control points");
    const double cap=request.value("spray_distance_adjustment_range_mm",0.);
    if(!std::isfinite(cap) || cap<0)throw std::runtime_error("Invalid authorized spray distance range");
    const bool precisionEnabled=request.value("precision_search_enabled",false);
    request["precision_search_enabled"]=precisionEnabled;
    const int requestedBudget=request.value("interval_repair_rounds",rws_native_planning::detail::maximumIntervalRepairRounds);
    const auto savedState=request.find("collision_workflow_state");
    const std::string savedSearchPolicy=savedState==request.end()?std::string():
        savedState->value("interval_search_policy",std::string());
    const bool restartIntervalStages=savedSearchPolicy=="percentage_7_stage_v4" ||
        savedSearchPolicy=="percentage_9_stage_pool_retry_v5" || savedSearchPolicy=="percentage_9_stage_then_pool_v6" ||
        savedSearchPolicy=="percentage_8_stage_then_pool_v7" || savedSearchPolicy=="percentage_8_stage_then_pool_v8" ||
        savedSearchPolicy=="percentage_8_stage_then_pool_v9" || savedSearchPolicy=="percentage_8_stage_then_pool_v10";
    if(restartIntervalStages && ((savedSearchPolicy=="percentage_7_stage_v4" && requestedBudget==7) ||
        (savedSearchPolicy=="percentage_9_stage_pool_retry_v5" && requestedBudget==9)))
        request["interval_repair_rounds"]=rws_native_planning::detail::maximumIntervalRepairRounds;
    const int budget=rws_native_planning::detail::intervalRepairBudget(request.value("interval_repair_rounds",rws_native_planning::detail::maximumIntervalRepairRounds));
    const int requestedControls=request.value("point_search_rounds",defaultSinglePointSearchRounds);
    request["interval_repair_rounds"]=budget;
    if(requestedControls<1 || requestedControls>1000)throw std::runtime_error("point_search_rounds must be in [1,1000]");
    const int controlBudget=std::min(requestedControls,defaultSinglePointSearchRounds);
    const int precisionIntervalBudget=precisionEnabled?maximumIntervalRepairRounds:0;
    const int precisionControlBudget=precisionEnabled?precisionSinglePointSearchRounds:0;
    J state=request.contains("collision_workflow_state")?std::move(request["collision_workflow_state"]):J::object();
    request.erase("collision_workflow_state");
    const auto transitionBControls = identifyTransitionBControls(request.at("points"));
    if(state.empty() && request.contains("collision_spray_settings"))
        rws_native_planning::detail::resolveCollisionSprayGeometry(request.at("points"), request.at("collision_spray_settings"));
    const bool legacyState=!state.empty() && state.value("policy_version",0)<2;
    J legacyHistory=state.value("legacy_search_history",J::array());
    if(legacyState) {
        legacyHistory=state.value("history",J::array());
        state["control_round"]=state.value("round",1);
        state["interval_round"]=1;
        state["history"]=J::array();
        state["search_cache"]=J::object();
    }
    if(restartIntervalStages) {
        legacyHistory.push_back({{"policy",savedSearchPolicy},{"history",state.value("history",J::array())},
            {"next_interval_round",state.value("interval_round",1)}});
        state["history"]=J::array();state["interval_round"]=1;state["interval_rounds_completed"]=0;
        state["precision_interval_round"]=1;
        state.erase("anchor_refinement_levels");
    }
    // Policy changes keep geometry. Old
    // candidate/cache ceilings belong to different ranges and are not reusable.
    const std::string previousSearchPolicy=state.value("interval_search_policy",std::string());
    const bool searchPolicyChanged=!state.empty() && previousSearchPolicy!=rws_native_planning::detail::intervalSearchPolicy;
    J policyMigrations=state.value("search_policy_migrations",J::array());
    constexpr int clearanceRepairPolicyVersion=2;
    const bool fallbackPolicyChanged=state.value("clearance_repair_policy",0)!=clearanceRepairPolicyVersion;
    const bool selectionPolicyChanged=state.value("candidate_selection_policy",std::string())!=selectionPolicy;
    if(searchPolicyChanged || fallbackPolicyChanged || selectionPolicyChanged) {
        policyMigrations.push_back({{"from",previousSearchPolicy},{"to",rws_native_planning::detail::intervalSearchPolicy},
            {"interval_round",state.value("interval_round",1)},{"round_budget",budget}});
        state["search_cache"]=J::object();
        state["anchor_clearance_limits"]=J::object();
        for(auto& point:request["points"]) {
            point.erase("collision_search_clearance_ceiling_m");
            point.erase("collision_search_clearance_m");
        }
    }
    int controlRound=state.value("control_round",1),intervalRound=state.value("interval_round",1);
    int controlRoundsCompleted=state.value("control_rounds_completed",std::max(0,controlRound-1));
    int precisionControlRound=std::max(1,state.value("precision_control_round",1));
    int precisionIntervalRound=std::max(1,state.value("precision_interval_round",1));
    const bool resumedIntervals=state.value("phase",std::string())=="intervals";
    bool standardControlsFinished=resumedIntervals || state.value("standard_controls_finished",false);
    bool precisionControlsFinished=state.value("precision_controls_finished",false);
    std::string workflowPhase=resumedIntervals?"intervals":"controls";
    // Obsolete keys included the complete candidate archive. Recompute searches
    // rather than reusing output-dependent keys or copying gigabytes of them.
    // Version 3 keys omit session and round metadata.
    constexpr int searchCacheKeyVersion=3;
    J cache=state.value("search_cache_key_version",0)==searchCacheKeyVersion && state.contains("search_cache")?
        std::move(state["search_cache"]):J::object();
    state.erase("search_cache");
    J history=state.value("history",J::array());
    J posePools=state.contains("pose_pools")?std::move(state["pose_pools"]):J::object();
    state.erase("pose_pools");
    // The archive is already a complete resumable copy of these pools. Store
    // it once, rather than duplicating every safe pose in workflow state.
    if(state.value("pose_pool_storage",std::string())=="candidate_layers" && request.contains("candidate_layers"))
        for(auto& layer:request["candidate_layers"])
            posePools[layer.at("control_id").dump()]=std::move(layer.at("poses"));
    request.erase("candidate_layers");
    if(selectionPolicyChanged)
        for(auto& poses:posePools)rws_native_planning::detail::refreshCandidatePoseRanks(poses,minimumClearance,directScoring);
    J anchorLimits=J::object();
    J anchorRefinements=state.value("anchor_refinement_levels",J::object());
    int nextId=state.value("next_id",0);
    const auto withinControlBounds=[&](const J& p) {
        if(p.is_null())return true;
        if(p.value("point_type",0)!=2 || request.value("transition_position_unbounded",false))return true;
        if(!p.contains("transition_center_m"))return true;
        return (vec(p.at("position_m"))-vec(p.at("transition_center_m"))).norm()<=
            request.value("transition_search_radius_mm",300.)*.001+1e-9;
    };
    for(const auto& p:request["points"])if(p.contains("collision_control_id")) {
        const auto id=p["collision_control_id"].template get<long long>();
        if(id<0 || id>=std::numeric_limits<int>::max())throw std::runtime_error("Invalid collision control identity");
        nextId=std::max(nextId,int(id)+1);
    }
    for(auto& p:request["points"]) {
        if(!p.contains("collision_control_id"))p["collision_control_id"]=nextId++;
        if(!p.contains("original_pose"))p["original_pose"]={{"position_m",p["position_m"]},{"quaternion_xyzw",p["quaternion_xyzw"]}};
        p.erase("collision_forward_direction");
        // Migrate old unqualified checkpoints that selected coverage roots
        // beyond the original control's authorized workspace. Keep all other
        // repairs and return only these controls to their immutable input.
        if(!state.empty() && !withinControlBounds(p)) {
            p["position_m"]=p["original_pose"]["position_m"];
            p["quaternion_xyzw"]=p["original_pose"]["quaternion_xyzw"];
            if(p.contains("spray"))p["spray"]["distance_mm"]=rws_native_planning::detail::projectedSprayMm(p["spray"],p);
            p.erase("robot_solution");
        }
    }
    J report, telemetry={{"workflow_policy_version",2},{"type","collision_workflow_progress"},{"stage","ik"},{"round",0},
        {"total_controls",request["points"].size()},{"ik_done",0},{"controls_done",0},
        {"scan_fraction",0.},{"repair_fraction",0.},{"final_fraction",0.}};
    telemetry["control_round_budget"]=controlBudget;
    telemetry["control_rounds_completed"]=controlRoundsCompleted;
    telemetry["interval_round_budget"]=budget;
    telemetry["transition_b_controls"] = transitionBControls;
    telemetry["precision_search_enabled"]=precisionEnabled;
    telemetry["precision_control_round_budget"]=precisionControlBudget;
    telemetry["precision_interval_round_budget"]=precisionIntervalBudget;
    const auto updateRoundProgress=[&]() {
        const int standardDone=std::clamp(intervalRound-1,0,budget);
        const int precisionDone=std::clamp(precisionIntervalRound-1,0,precisionIntervalBudget);
        telemetry["control_rounds_completed"]=controlRoundsCompleted;
        telemetry["precision_control_rounds_completed"]=std::clamp(precisionControlRound-1,0,precisionControlBudget);
        telemetry["interval_rounds_completed"]=standardDone;
        telemetry["precision_interval_rounds_completed"]=precisionDone;
        telemetry["repair_fraction"]=double(standardDone+precisionDone)/(budget+precisionIntervalBudget);
    };
    updateRoundProgress();
    telemetry["repair_progress_basis"]="completed_round_work_not_safety";
    telemetry["candidate_selection_policy"]=rws_native_planning::detail::collisionPoseSelectionDescription(minimumClearance,directScoring);
    const auto stopped=[&](){return cancelled && cancelled();};
    const auto emit=[&](){publish(telemetry.dump());};
    const auto save=[&](){
        request["candidate_layers"]=J::array();
        for(std::size_t i=0;i<request["points"].size();++i) {
            const auto& p=request["points"][i];const auto key=p.at("collision_control_id").dump();
            if(!posePools.contains(key))posePools[key]=J::array({rws_native_planning::detail::originalPoseEntry(p)});
            request["candidate_layers"].push_back({{"point_index",i},{"control_id",p.at("collision_control_id")},{"poses",posePools[key]}});
        }
        request["candidate_format"]="rws.free.oringe";request["candidate_format_version"]=1;
        request["safe_pose_limit"]=rws_native_planning::detail::maximumSafeOptimizationPoses;
        const int round=workflowPhase=="controls"?controlRound:intervalRound;
        state={{"policy_version",2},{"clearance_repair_policy",clearanceRepairPolicyVersion},{"candidate_selection_policy",selectionPolicy},{"phase",workflowPhase},{"control_round",controlRound},
            {"interval_round",intervalRound},{"interval_search_policy",rws_native_planning::detail::intervalSearchPolicy},{"legacy_search_history",legacyHistory},{"round",round},{"next_id",nextId},{"search_cache_key_version",searchCacheKeyVersion},{"search_cache",cache},{"history",history},
            {"anchor_clearance_limits",anchorLimits},{"anchor_refinement_levels",anchorRefinements},{"search_policy_migrations",policyMigrations}};
        J summary=J::object();
        for(const auto* key:{"success","cancelled","error","collision_intervals","collision_samples","unknown_intervals","unknown_samples","ik_failed_samples","dense_points","collision_ranges","unresolved_ranges","physical_collision_samples","clearance_violation_samples","minimum_collision_free_clearance_m","edge_safety_metrics","validation_pending"})
            if(report.contains(key))summary[key]=report[key];
        state["interval_rounds_completed"]=telemetry["interval_rounds_completed"];
        state["control_rounds_completed"]=controlRoundsCompleted;
        state["standard_controls_finished"]=standardControlsFinished;
        state["precision_controls_finished"]=precisionControlsFinished;
        state["precision_control_round"]=precisionControlRound;
        state["precision_interval_round"]=precisionIntervalRound;
        state["pose_pool_storage"]="candidate_layers";
        state["last_validation_summary"]=summary;
        request["collision_workflow_state"]=std::move(state);
        checkpoint(request);
        state=std::move(request["collision_workflow_state"]);
        request.erase("collision_workflow_state");

    };
    const auto measuredSafe=[](const J& r){
        return r.value("success",false) && !r.value("validation_pending",false) && !r.value("cancelled",false) && !r.contains("error") &&
            r.value("collision_intervals",1)==0 && r.value("collision_samples",1)==0 &&
            r.value("unknown_samples",1)==0 && r.value("ik_failed_samples",1)==0;
    };
    const auto unsafeScore=[](const J& r) {
        const auto unknown=r.value("unknown_samples",1000000000LL)+r.value("ik_failed_samples",1000000000LL);
        return std::make_pair(r.value("collision_samples",1000000000LL)+unknown,unknown);
    };
    const auto edgeUnsafeCounts=[](const J& r,const std::vector<std::size_t>& parent) {
        std::vector<long long> counts;
        for(const auto& range:r.value("unresolved_ranges",r.value("collision_ranges",J::array()))) {
            auto edge=range.at("edge_index").template get<std::size_t>();
            if(!parent.empty())edge=parent.at(edge);
            if(counts.size()<=edge)counts.resize(edge+1,0);
            counts[edge]+=range.at("end_sample").template get<long long>()-
                range.at("start_sample").template get<long long>()+1;
        }
        return counts;
    };
    const auto edgeCount=[](const std::vector<long long>& counts,std::size_t edge) {
        return edge<counts.size()?counts[edge]:0LL;
    };
    const auto refreshStats=[&](const J& r) {
        for(const auto* key:{"safe_intervals","collision_intervals","unknown_intervals","safe_samples","collision_samples","unknown_samples","ik_failed_samples","dense_points","acceleration","timing","minimum_safe_clearance_m","physical_collision_samples","clearance_violation_samples","minimum_collision_free_clearance_m"})
            if(r.contains(key))telemetry[key]=r[key];
        emit();
    };
    const auto scan=[&](bool final){
        auto q=rws_native_planning::detail::collisionWorkflowComputeRequest(request);q["native_interval_scan"]=true;
        if(final) {
            telemetry["round"]=0;
            telemetry["round_budget"]=0;
            telemetry.erase("collision_intervals");
        }
        telemetry["stage"]=final?"final_review":"interval_scan";emit();
        if(final)rws_native_planning::detail::configureCntCollisionReview(q);
        // Dense samples own their derived spray targets. Inheriting a source
        // transition box would incorrectly reject the repaired interior path.
        // Original control constraints are checked separately above.
        if(!final)for(auto& point:q["points"])point["point_type"]=1;
        auto r=evaluate(q);
        // The bridge only needs summaries and unresolved ranges, never the
        // hundred-thousand-row dense joint chain. Controls are exported below.
        r.erase("joint_samples");
        for(const auto* key:{"safe_intervals","collision_intervals","unknown_intervals","safe_samples","collision_samples","unknown_samples","ik_failed_samples","dense_points","acceleration","timing","minimum_safe_clearance_m","physical_collision_samples","clearance_violation_samples","minimum_collision_free_clearance_m"})
            if(r.contains(key))telemetry[key]=r[key];
        if(!r.contains("error") && !r.value("cancelled",false)) {
            if(final)telemetry["final_fraction"]=measuredSafe(r)?1.:.95;
            else telemetry["scan_fraction"]=1.;
        }
        emit();return r;
    };
    const auto reuseSavedPoses=[&](int round,bool precision) {
        if(stopped() || report.contains("error") || report.value("cancelled",false) || measuredSafe(report))return;
        std::set<long long> endpointIds;
        const auto ranges=precision?report.value("collision_ranges",J::array()):
            report.value("unresolved_ranges",report.value("collision_ranges",J::array()));
        for(const auto& range:ranges) {
            const auto e=range.at("edge_index").template get<std::size_t>();
            for(auto i:{e,e+1})endpointIds.insert(request["points"].at(i).at("collision_control_id").template get<long long>());
        }
        bool alternatives=false;
        for(auto id:endpointIds) {
            const auto key=J(id).dump();
            if(posePools.contains(key) && posePools[key].size()>1){alternatives=true;break;}
        }
        if(!alternatives){
            history.push_back({{"round",round},{"search_pass",precision?"precision":"standard"},{"phase","saved_candidate_retry"},
                {"stop_reason","no_alternative_saved_safe_poses"},{"collision_intervals",report.value("collision_intervals",0)}});
            return;
        }
        auto q=rws_native_planning::detail::collisionWorkflowComputeRequest(request);
        q["candidate_pool_retry_sweeps"]=2;q["candidate_pool_retry_record_trials"]=false;
        telemetry["stage"]="interval_repair";telemetry["interval_repair_round"]=round;
        telemetry["interval_repair_phase"]="saved_candidate_retry";emit();
        const auto before=report;
        const auto retried=retryNativeCandidatePools(std::move(q),evaluate,&posePools,&report,cancelled,[&](const J& event){
            telemetry["candidate_pool_retry"]=event;emit();
        },precision);
        if(!retried.at("changes").empty())request["points"]=retried.at("repaired_request").at("points");
        report=retried.at("final_validation");
        J record={{"round",round},{"search_pass",precision?"precision":"standard"},{"phase","saved_candidate_retry"},
            {"changes",retried.at("changes")},{"sweeps",retried.at("history")},
            {"elapsed_seconds",retried.at("elapsed_seconds")},{"validation_pending",false},
            {"intervals_before",before.value("collision_intervals",0)},
            {"collision_samples_before",before.value("collision_samples",0)},
            {"collision_intervals",report.value("collision_intervals",0)},
            {"collision_samples",report.value("collision_samples",0)},
            {"physical_collision_samples",report.value("physical_collision_samples",0)}};
        history.push_back(std::move(record));
        refreshStats(report);
    };
    // One complete geometric candidate set per search; CUDA alone splits by
    // its current seed-row capacity. A cached search is tied to exact inputs.
    constexpr int strictClearanceRounds=6;
    const double intervalFallbackFloor=std::max(0.,minimumClearance-.001);
    const auto searchRequest=[&](J point,const SphericalSearchStage& stage,bool endpoint,bool precision)->J {
        if(!point.contains("spray"))throw std::runtime_error("Repair anchor has no fixed spray target");
        J q=rws_native_planning::detail::collisionWorkflowComputeRequest(request,false);q["native_interval_scan"]=false;
        q["single_point_coverage"]=true;q["collision_endpoint_coverage_only"]=endpoint;
        q["compact_transport"]=false;
        q["retained_safe_pose_count"]=rws_native_planning::detail::maximumSafeOptimizationPoses;
        if(endpoint)applyIntervalSearchStage(q,stage.index,cap,precision);
        else applySphericalSearchStage(q,stage);
        if(endpoint && clearanceEnabled)
            q["clearance_fallback_floor_m"]=intervalFallbackFloor;
        const auto& s=point["spray"];
        const double sourceMm=s.value("source_distance_mm",s.value("distance_mm",0.));
        const double d=std::abs(sourceMm)<=1000.*zeroSprayDistanceToleranceMeters?0.:sourceMm;
        const double multiplier = isTransitionBControl(point) ? transitionBSprayDistanceMultiplier : 1.0;
        const double adjustment = cap * stage.distanceFraction * multiplier;
        q["points"]=J::array({point});q["points"][0]["time_s"]=0.;
        q["points"][0].erase("collision_transition_b");
        q["points"][0]["position_m"]=point["original_pose"]["position_m"];
        q["points"][0]["quaternion_xyzw"]=point["original_pose"]["quaternion_xyzw"];
        // An inserted anchor's fixed target belongs to the repaired edge.
        // Rebuild its seed on the saved spray ray, including on checkpoint retry.
        if(point.contains("collision_parent_edge") || request.contains("collision_spray_settings")) {
            auto& seed=q["points"][0];
            seed["quaternion_xyzw"]=s.value("source_quaternion_xyzw",point.at("quaternion_xyzw"));
            seed["position_m"]=xyz(.001*(vec(s.at("target_mm"))-d*(quat(seed["quaternion_xyzw"])*vec(s.at("axis_tool")).normalized())));
        }
        q["points"][0]["spray"]["distance_mm"]=d;
        q["points"][0].erase("collision_control_id");
        // Spray distance is signed. Preserve the complete authorized interval,
        // including negative values and intervals that cross zero.
        q["point_search_min_distances_m"]=J::array({(d-adjustment)*.001});
        q["point_search_max_distances_m"]=J::array({(d+adjustment)*.001});
        q["point_search_maximum_clearances_m"]=J::array({1e100});
        return q;
    };
    const auto searchKey=[](J inputs) {
        for(const auto* field:{"interval_search_policy","interval_search_stage","point_search_rounds",
            "interval_repair_rounds","spray_distance_adjustment_range_mm"})inputs.erase(field);
        auto& inputPoint=inputs["points"][0];
        for(const auto* field:{"collision_search_clearance_m","collision_search_clearance_ceiling_m",
            "collision_clearance_qualified","collision_clearance_status","collision_selection"})inputPoint.erase(field);
        return inputs.dump();
    };
    const auto applySearchPose=[](J point,const J& previous) {
        for(const auto* field:{"position_m","quaternion_xyzw","collision_search_clearance_m",
            "collision_clearance_qualified","collision_clearance_status","collision_selection"})
            if(previous.contains(field))point[field]=previous[field];
        point["spray"]["distance_mm"]=previous["spray"]["distance_mm"];
        point.erase("robot_solution");
        return point;
    };
    const auto searchMany=[&](const std::vector<J>& points,const SphericalSearchStage& stage,bool endpoint,bool precision)->std::vector<J> {
        const bool deferFallback=endpoint && clearanceEnabled && stage.index<=strictClearanceRounds;
        std::vector<J> selected(points.size());
        std::vector<std::size_t> pending;
        std::vector<std::string> keys;
        J q;
        for(std::size_t i=0;i<points.size();++i) {
            auto single=searchRequest(points[i],stage,endpoint,precision);
            const auto key=searchKey(single);
            const auto cached=cache.find(key);
            // Keep the standard interval schedule when two stages collapse
            // to the same grid, for example when distance authorization is zero.
            if(cached!=cache.end() && (!endpoint || precision || cached->value("standard_interval_stage",0)==stage.index)
                && withinControlBounds(cached->at("selected"))) {
                const auto& previous=cached->at("selected");
                if(!previous.is_null() && (!deferFallback || previous.value("collision_clearance_qualified",false)))
                    selected[i]=applySearchPose(points[i],previous);
                continue;
            }
            if(endpoint && clearanceEnabled && stage.index==strictClearanceRounds+1) {
                const J* bestFallback=nullptr;
                double bestGap=0.;
                for(int round=1;round<=strictClearanceRounds;++round) {
                    const auto earlier=intervalSearchStage(round,precision);
                    const auto previous=cache.find(searchKey(searchRequest(points[i],earlier,true,precision)));
                    if(previous==cache.end())continue;
                    const auto& candidate=previous->at("selected");
                    if(candidate.is_null() || candidate.value("collision_clearance_qualified",false) ||
                        !withinControlBounds(candidate))continue;
                    const double gap=candidate.value("collision_search_clearance_m",0.);
                    if(gap<intervalFallbackFloor || gap<=bestGap)continue;
                    bestGap=gap;
                    bestFallback=&candidate;
                }
                if(bestFallback) {
                    selected[i]=applySearchPose(points[i],*bestFallback);
                    continue;
                }
            }
            if(pending.empty()) {
                q=single;q["points"]=J::array();
                q["point_search_min_distances_m"]=J::array();
                q["point_search_max_distances_m"]=J::array();
                q["point_search_maximum_clearances_m"]=J::array();
            }
            auto point=single["points"][0];point["time_s"]=double(pending.size());
            q["points"].push_back(point);
            q["point_search_min_distances_m"].push_back(single["point_search_min_distances_m"][0]);
            q["point_search_max_distances_m"].push_back(single["point_search_max_distances_m"][0]);
            q["point_search_maximum_clearances_m"].push_back(single["point_search_maximum_clearances_m"][0]);
            pending.push_back(i);keys.push_back(key);
        }
        if(pending.empty())return selected;
        telemetry["stage"]=endpoint?"interval_repair":"collision";
        auto searchProgress = telemetry;
        const auto fallbackFloor=q.find("clearance_fallback_floor_m");
        if(fallbackFloor!=q.end()) {
            searchProgress["clearance_fallback_floor_m"]=*fallbackFloor;
            searchProgress["clearance_fallback_deferred"]=deferFallback;
        }
        searchProgress["searched_transition_b_points"] = std::count_if(pending.begin(), pending.end(),
            [&](std::size_t index) { return isTransitionBControl(points[index]); });
        searchProgress["effective_distance_step_mm"] = stage.distanceStepMm;
        searchProgress["transition_b_distance_adjustment_mm"] =
            cap * stage.distanceFraction * transitionBSprayDistanceMultiplier;
        publish(searchProgress.dump());
        const auto result=evaluate(q);
        if(result.contains("error") || result.value("cancelled",false))throw std::runtime_error(result.value("error",std::string("Repair search cancelled")));
        std::size_t candidates=0,safe=0;
        double minimumSelected=std::numeric_limits<double>::infinity();
        for(const auto& layer:result.value("candidate_layers",J::array())) {
            const auto slot=layer.at("point_index").template get<std::size_t>();
            if(slot>=pending.size())throw std::runtime_error("Invalid batched search point index");
            auto point=points[pending[slot]];
            J best;rws_native_planning::detail::CollisionPoseRank bestRank;
            std::vector<std::pair<const J*,rws_native_planning::detail::CollisionPoseRank>> ranked;
            rws_native_planning::detail::QualifiedMovementRange tcpRange;
            for(const auto& c:layer.at("candidates")) {
            ++candidates;
            if(!c.value("ik_valid",false) || !c.contains("native_fk_tcp_pose") || !c.contains("min_distance_m") || !c["min_distance_m"].is_number())continue;
            const double gap=c["min_distance_m"].template get<double>();
            const auto reason=c.value("rejection",std::string());
            const bool qualified=c.value("valid",false) && reason.empty() && (!clearanceEnabled || gap>minimumClearance);
            if(!std::isfinite(gap) || gap<0. || (!qualified && !rws_native_planning::detail::clearanceOnlyRejection(reason,gap)))continue;
            if(!qualified && fallbackFloor!=q.end() && gap<fallbackFloor->template get<double>())continue;
            if(qualified)++safe;const auto& pose=c["native_fk_tcp_pose"];
            const auto& ref=point["original_pose"];
            const auto rank=rws_native_planning::detail::collisionPoseRank(qualified,gap,minimumClearance,
                (vec(pose["position_m"])-vec(ref["position_m"])).norm(),
                quat(pose["quaternion_xyzw"]).angularDistance(quat(ref["quaternion_xyzw"])),
                rws_native_planning::detail::sprayDeltaM(point,rws_native_planning::detail::candidateSprayMm(c,point["spray"],pose)),directScoring);
            if(qualified) {
                const auto key=point.at("collision_control_id").dump();
                if(!posePools.contains(key))posePools[key]=J::array({rws_native_planning::detail::originalPoseEntry(point)});
                auto candidatePoint=point;candidatePoint["position_m"]=pose["position_m"];candidatePoint["quaternion_xyzw"]=pose["quaternion_xyzw"];
                candidatePoint["spray"]["distance_mm"]=rws_native_planning::detail::candidateSprayMm(c,point["spray"],pose);
                rws_native_planning::detail::retainSafePose(posePools[key],candidatePoint,c,minimumClearance,stage.index,"collision_spherical",directScoring);
            }
            tcpRange.include(rank);
                ranked.emplace_back(&c,rank);
            }
            for(auto& [candidate,rank]:ranked) {
                rws_native_planning::detail::scoreQualifiedPose(rank,tcpRange);
                const bool largestFallback=fallbackFloor!=q.end() && bestRank.valid &&
                    !rank.qualified && !bestRank.qualified && rank.clearance!=bestRank.clearance;
                if(largestFallback ? rank.clearance>bestRank.clearance :
                    rws_native_planning::detail::betterCollisionPose(rank,bestRank)) {
                    best=*candidate;
                    bestRank=rank;
                }
            }
            if(!best.is_null()) {
                const double clearance=bestRank.clearance;const bool bestQualified=bestRank.qualified;
                auto& value=selected[pending[slot]];
                value=point;value["position_m"]=best["native_fk_tcp_pose"]["position_m"];
                value["quaternion_xyzw"]=best["native_fk_tcp_pose"]["quaternion_xyzw"];
                value["collision_search_clearance_m"]=clearance;
                value["collision_clearance_qualified"]=bestQualified;
                value["collision_selection"]=bestRank.json();
                telemetry["last_selected_pose"]=bestRank.json();
                value["collision_clearance_status"]=bestQualified?"qualified":"clearance_insufficient";
                value["spray"]["distance_mm"]=rws_native_planning::detail::candidateSprayMm(best,value["spray"],value);
                value.erase("robot_solution");minimumSelected=std::min(minimumSelected,clearance);
            }
        }
        telemetry["retained_candidate_count"]=candidates;
        telemetry["candidate_count"]=result.value("coverage_summary",J::object()).value("seed_count",candidates);
        telemetry["safe_candidate_count"]=result.value("coverage_summary",J::object()).value("passed_seeds",safe);
        telemetry["minimum_clearance_m"]=std::isfinite(minimumSelected)?J(minimumSelected):J();emit();
        for(std::size_t slot=0;slot<pending.size();++slot) {
            auto& entry=cache[keys[slot]];
            entry={{"selected",selected[pending[slot]]}};
            if(endpoint && !precision)entry["standard_interval_stage"]=stage.index;
        }
        save();
        if(deferFallback)for(auto& point:selected)
            if(!point.is_null() && !point.value("collision_clearance_qualified",false))point=nullptr;
        return selected;
    };
    emit();save();
    // Validate the supplied first candidate without repeating upstream search.
    auto controls=rws_native_planning::detail::collisionWorkflowComputeRequest(request);controls["native_interval_scan"]=false;
    report=evaluate(controls);
    if(report.contains("error") || report.value("cancelled",false))return report;
    if(request.value("collision_preferred_configuration",std::string()).empty())for(const auto& diagnostic:report.value("diagnostics",J::array()))
        if(diagnostic.value("code",std::string())=="collision_main_configuration_v1") {
            const auto preference=J::parse(diagnostic.at("message").template get<std::string>());
            request["collision_preferred_configuration"]=preference.at("configuration");
            request["collision_configuration_reference_joints"]=preference.at("reference_joints");
            break;
        }

    std::size_t ikDone=0,controlDone=0;
    std::set<std::size_t> seen,ikPassed;
    std::vector<std::size_t> failed;
    std::vector<std::string> controlStates(request["points"].size(),"ik_failed");
    const auto refreshControls=[&]() {
        telemetry["ik_done"]=ikPassed.size();
        telemetry["ik_failed_controls"]=request["points"].size()-ikPassed.size();
        telemetry["collision_controls"]=std::count(controlStates.begin(),controlStates.end(),"collision")+std::count(controlStates.begin(),controlStates.end(),"clearance_insufficient");
        telemetry["clearance_insufficient_controls"]=std::count(controlStates.begin(),controlStates.end(),"clearance_insufficient");
        telemetry["unknown_controls"]=std::count(controlStates.begin(),controlStates.end(),"unknown");
        telemetry["controls_done"]=controlDone;
    };
    for(const auto& layer:report.value("candidate_layers",J::array())) {
        const auto index=layer.at("point_index").template get<std::size_t>();
        if(index>=request["points"].size())continue;
        seen.insert(index);
        bool valid=false,hasCollision=false,hasClearance=false,hasUnknown=false,hasIk=layer.value("ik_valid_candidates",std::size_t(0))>0;
        for(const auto& c:layer.at("candidates")) {
            const auto reason=c.value("rejection",std::string());
            // Explicit native kinematic evidence wins, including explicit false.
            // Legacy measured collision reports remain readable for old checkpoints.
            const double gap=c.contains("min_distance_m") && c["min_distance_m"].is_number()?
                c["min_distance_m"].template get<double>():std::numeric_limits<double>::quiet_NaN();
            if(c.value("ik_valid",!layer.contains("ik_valid_candidates") &&
                (c.value("valid",false) || rws_native_planning::detail::collisionSafetyRejection(reason,gap))))hasIk=true;
            if(c.value("ik_valid",true) && std::isfinite(gap) && gap>=0. &&
                (reason.empty() || rws_native_planning::detail::clearanceOnlyRejection(reason,gap))) {
                auto& p=request["points"][index];
                if(!p.contains("collision_search_clearance_m") || gap>p.value("collision_search_clearance_m",0.)) {
                    p["collision_search_clearance_m"]=gap;
                    p["collision_clearance_qualified"]=reason.empty();
                    p["collision_clearance_status"]=reason.empty()?"qualified":"clearance_insufficient";
                }
            }
            if(c.value("valid",false) && c.value("ik_valid",true) && reason.empty())valid=true;
            else if(c.value("ik_valid",hasIk)) {
                if(rws_native_planning::detail::collisionSafetyRejection(reason,gap)){
                    hasCollision=true;hasClearance=hasClearance || rws_native_planning::detail::clearanceOnlyRejection(reason,gap);
                }
                else hasUnknown=true;
            }
        }
        if(hasIk)ikPassed.insert(index);
        controlStates[index]=valid?"safe":!hasIk?"ik_failed":hasUnknown?"unknown":hasClearance?"clearance_insufficient":hasCollision?"collision":"unknown";
        const auto poolKey=request["points"][index].at("collision_control_id").dump();
        if(!posePools.contains(poolKey))posePools[poolKey]=J::array({rws_native_planning::detail::originalPoseEntry(request["points"][index])});
        auto& original=posePools[poolKey][0];
        const bool originalChecked=(vec(original["point"]["position_m"])-vec(request["points"][index]["position_m"])).norm()<1e-7 &&
            quat(original["point"]["quaternion_xyzw"]).angularDistance(quat(request["points"][index]["quaternion_xyzw"]))<1e-7;
        if(originalChecked) {
            original["state"]=controlStates[index];original["configurations"]=J::array();
            for(const auto& c:layer.at("candidates"))if(c.value("valid",false) && c.value("ik_valid",false) && c.contains("q_rad"))original["configurations"].push_back(c);
        }
        if(valid)++controlDone;else failed.push_back(index);
    }
    for(std::size_t i=0;i<request["points"].size();++i)if(!seen.count(i))failed.push_back(i);
    if(resumedIntervals || standardControlsFinished) {
        failed.erase(std::remove_if(failed.begin(),failed.end(),[&](auto index){
            return request["points"][index].contains("collision_parent_edge");
        }),failed.end());
    }
    ikDone=ikPassed.size();
    refreshControls();telemetry["stage"]="collision";emit();
    const auto runControlRound=[&](int round,bool precision) {
        const auto stage=precision?precisionSinglePointStage(round):standardSinglePointStage(request,round);
        telemetry["search_pass"]=precision?"precision":"standard";
        telemetry["round"]=telemetry["control_round"]=round;
        telemetry["round_budget"]=precision?precisionControlBudget:controlBudget;
        telemetry["control_search_parameters"]=sphericalSearchTelemetry(stage,cap,
            precision?precisionSinglePointSearchPolicy:standardSinglePointSearchPolicy,
            precision?precisionControlBudget:controlBudget);
        emit();
        std::vector<std::size_t> remaining;
        std::vector<J> pending;
        for(const auto index:failed)pending.push_back(request["points"][index]);
        const auto repaired=searchMany(pending,stage,false,precision);
        for(std::size_t slot=0;slot<failed.size();++slot) {
            const auto index=failed[slot];const auto& p=repaired[slot];
            if(p.is_null())remaining.push_back(index);else {
                const bool qualified=p.value("collision_clearance_qualified",false);
                request["points"][index]=p;report["validation_pending"]=true;
                ikPassed.insert(index);
                if(qualified){++controlDone;controlStates[index]="safe";}
                else {remaining.push_back(index);controlStates[index]="clearance_insufficient";}
            }
        }
        failed=std::move(remaining);ikDone=ikPassed.size();
        refreshControls();
    };
    if(!standardControlsFinished) {
        for(int round=std::max(controlRound,controlRoundsCompleted+1);
            round<=controlBudget && !failed.empty() && !stopped();++round) {
            controlRound=round;
            runControlRound(round,false);
            if(!stopped())controlRoundsCompleted=round;
            updateRoundProgress();emit();save();
        }
        standardControlsFinished=!stopped();
    }
    if(precisionEnabled && !precisionControlsFinished && !stopped()) {
        workflowPhase="controls";
        for(;precisionControlRound<=precisionControlBudget && !failed.empty() && !stopped();) {
            runControlRound(precisionControlRound,true);
            if(!stopped())++precisionControlRound;
            updateRoundProgress();emit();save();
        }
        precisionControlsFinished=!stopped();
    }
    if(failed.empty()) {telemetry["ik_done"]=request["points"].size();emit();}
    workflowPhase="intervals";
    if(!stopped())save();
    // Even a clearance-only fallback must be scanned. One unfinished control
    // must not hold every independent safe interval in an obsolete repair list.
    report=scan(false);
    J bestValidatedPoints, bestValidation;
    const auto rememberBest=[&]() {
        if(report.contains("error") || report.value("cancelled",false) ||
            report.value("validation_pending",false) || !report.contains("collision_samples") ||
            !report.contains("unknown_samples") || !report.contains("ik_failed_samples"))return;
        if(bestValidation.is_null() || unsafeScore(report)<=unsafeScore(bestValidation)) {
            bestValidatedPoints=request["points"];
            bestValidation=report;
        }
    };
    rememberBest();
    bool noPrecisionCollisionRanges=false;
    while(!stopped()) {
        if(report.contains("error") || report.value("cancelled",false))break;
        if(measuredSafe(report))break;
        const bool precision=intervalRound>budget;
        auto& round=precision?precisionIntervalRound:intervalRound;
        const int roundBudget=precision?precisionIntervalBudget:budget;
        if(round>roundBudget)break;
        const auto repairRanges=[&](const J& r) {
            if(precision)return r.value("collision_ranges",J::array());
            return r.value("unresolved_ranges",r.value("collision_ranges",J::array()));
        };
        std::set<std::size_t> edges;
        for(const auto& range:repairRanges(report))edges.insert(range.at("edge_index").template get<std::size_t>());
        if(precision && edges.empty()) {
            noPrecisionCollisionRanges=true;
            break;
        }
        telemetry["stage"]="interval_repair";
        telemetry["search_pass"]=precision?"precision":"standard";
        telemetry["round"]=telemetry["interval_repair_round"]=round;
        telemetry["round_budget"]=roundBudget;
        telemetry["interval_search_parameters"]=intervalSearchTelemetry(round,cap,precision);
        telemetry.erase("candidate_pool_retry");
        const auto finishRound=[&]() {
            rememberBest();
            ++round;
            telemetry["processed_intervals"]=edges.size();
            updateRoundProgress();save();emit();
        };
        if(round==intervalCandidatePoolRound) {
            telemetry["interval_repair_phase"]="saved_candidate_retry";
            telemetry["round_interval_total"]=edges.size();telemetry["remaining_intervals"]=edges.size();
            telemetry["processed_intervals"]=0;telemetry.erase("current_interval");telemetry.erase("searched_endpoints");
            emit();
            reuseSavedPoses(round,precision);
            if(stopped() || report.contains("error") || report.value("cancelled",false))break;
            finishRound();
            continue;
        }
        if(edges.empty()) {
            const int seeds=request.value("interval_ik_seed_count",2);
            if(report.value("ik_failed_samples",0)>0 && seeds<64) {
                request["interval_ik_seed_count"]=std::min(64,seeds*4);
                finishRound();report=scan(false);continue;
            }
            report["failure_reason"]="IK failure or unknown detection; no collision range is certified repairable";break;
        }
        if(clearanceEnabled) {
            J changes=J::array();
            const auto trial=retryUnqualifiedHelperPoints(request,posePools,edges,minimumClearance,evaluate,changes);
            if(stopped())break;
            if(!trial.is_null()) {
                auto previousPoints=std::move(request["points"]);
                auto previousReport=report;
                request["points"]=trial;
                report=scan(false);
                if(stopped() || report.value("cancelled",false)) {
                    request["points"]=std::move(previousPoints);
                    break;
                }
                const auto beforeCounts=edgeUnsafeCounts(previousReport,{});
                const auto afterCounts=edgeUnsafeCounts(report,{});
                std::set<std::pair<long long,long long>> oldUnsafeEdges;
                const auto edgeIdentity=[](const J& points,std::size_t edge) {
                    return std::make_pair(points.at(edge).at("collision_control_id").template get<long long>(),
                        points.at(edge+1).at("collision_control_id").template get<long long>());
                };
                for(std::size_t edge=0;edge<beforeCounts.size();++edge)
                    if(beforeCounts[edge])oldUnsafeEdges.insert(edgeIdentity(previousPoints,edge));
                bool newUnsafe=false;
                for(std::size_t edge=0;edge<afterCounts.size();++edge)
                    if(afterCounts[edge] && !oldUnsafeEdges.count(edgeIdentity(request["points"],edge)))newUnsafe=true;
                if(!report.contains("error") && !newUnsafe && unsafeScore(report)<unsafeScore(previousReport) &&
                    report.value("physical_collision_samples",0)<=previousReport.value("physical_collision_samples",0) &&
                    unsafeScore(report).second<=unsafeScore(previousReport).second) {
                    history.push_back({{"phase","helper_point_retry"},{"round",round},
                        {"search_pass",precision?"precision":"standard"},{"changes",changes},
                        {"collision_intervals",report.value("collision_intervals",0)},
                        {"collision_samples",report.value("collision_samples",0)}});
                    rememberBest();save();
                    edges.clear();
                    for(const auto& range:repairRanges(report))edges.insert(range.at("edge_index").template get<std::size_t>());
                    if(measuredSafe(report) || edges.empty()) {finishRound();continue;}
                } else {
                    request["points"]=std::move(previousPoints);
                    report=std::move(previousReport);
                    refreshStats(report);
                }
            }
        }
        telemetry["interval_repair_phase"]="search";
        telemetry["round_interval_total"]=edges.size();
        telemetry["remaining_intervals"]=edges.size();telemetry["processed_intervals"]=0;emit();
        const auto roundStartReport=report;
        auto bestPoints=request["points"];auto bestReport=report;
        const auto rejectInvalidTrial=[&](const J& retainedPoints,const J& retainedReport) {
            if(stopped() || report.value("cancelled",false) || !report.contains("error") ||
                retainedReport.contains("error"))return false;
            const auto diagnostics=report.value("diagnostics",J::array());
            const bool invalidTrajectory=std::any_of(diagnostics.begin(),diagnostics.end(),[](const J& diagnostic) {
                return diagnostic.value("code",std::string())=="invalid_trajectory";
            });
            if(!invalidTrajectory)return false;
            history.push_back({{"round",round},{"search_pass",precision?"precision":"standard"},
                {"phase","invalid_trial_rejected"},{"diagnostics",diagnostics},
                {"collision_intervals",retainedReport.value("collision_intervals",0)},
                {"collision_samples",retainedReport.value("collision_samples",0)}});
            request["points"]=retainedPoints;
            report=retainedReport;
            refreshStats(report);
            finishRound();
            return true;
        };
        bool endpointRejected=false,anchorsRejected=false;
        // Deduplicate shared endpoints, then rebuild/recheck the entire path.
        std::set<std::size_t> endpoints;
        for(auto edge:edges){endpoints.insert(edge);endpoints.insert(edge+1);}
        std::vector<J> endpointPoints;
        for(auto index:endpoints)endpointPoints.push_back(request["points"].at(index));
        telemetry["current_interval"]=*edges.begin();
        telemetry["searched_endpoints"]=endpointPoints.size();
        const auto stage=intervalSearchStage(round,precision);
        const auto endpointResults=searchMany(endpointPoints,stage,true,precision);
        std::size_t endpointSlot=0,endpointFallbacks=0;
        std::vector<std::size_t> fallbackEndpoints;
        for(auto index:endpoints) {
            if(stopped())break;
            telemetry["current_interval"]=index;const auto& p=endpointResults[endpointSlot++];
            if(!p.is_null()) {
                request["points"][index]=p;
                if(!p.value("collision_clearance_qualified",false)) {++endpointFallbacks;fallbackEndpoints.push_back(index);}
            }
            emit();
        }
        report=scan(false);
        telemetry["path_validation_pending"]=false;telemetry["pending_clearance_replacements"]=0;emit();
        if(rejectInvalidTrial(bestPoints,bestReport))continue;
        if(report.contains("error") || report.value("cancelled",false)){request["points"]=bestPoints;break;}
        if(!fallbackEndpoints.empty()) {
            // Mandatory collision-free, short-clearance replacements form the
            // baseline. Compare optional qualified updates against that baseline,
            // without rolling back fallbacks or blocking unrelated helper work.
            const auto trialPoints=request["points"];const auto trialReport=report;
            for(auto index:fallbackEndpoints)bestPoints[index]=trialPoints[index];
            request["points"]=bestPoints;bestReport=scan(false);
            if(bestReport.contains("error") || bestReport.value("cancelled",false)){report=bestReport;break;}
            request["points"]=trialPoints;report=trialReport;refreshStats(report);
        }
        telemetry["unqualified_clearance_replacements"]=endpointFallbacks;
        // Independent endpoint groups have disjoint affected neighbor edges.
        // Keep a group's improvement even when a distant group regresses.
        if(!bestReport.value("validation_pending",false) && !report.contains("error") && !report.value("cancelled",false)) {
            const auto before=edgeUnsafeCounts(bestReport,{}),after=edgeUnsafeCounts(report,{});
            std::vector<std::vector<std::size_t>> groups;
            for(auto index:endpoints) {
                if(groups.empty() || index>groups.back().back()+1)groups.push_back({});
                groups.back().push_back(index);
            }
            std::vector<std::size_t> rejected;
            for(const auto& group:groups) {
                const auto first=group.front()?group.front()-1:0;
                const auto last=std::min(group.back(),bestPoints.size()-2);
                long long oldCount=0,newCount=0;
                for(auto edge=first;edge<=last;++edge){oldCount+=edgeCount(before,edge);newCount+=edgeCount(after,edge);}
                if(newCount>oldCount)rejected.insert(rejected.end(),group.begin(),group.end());
            }
            if(!rejected.empty()) {
                for(auto index:rejected) {
                    auto retained=bestPoints[index];
                    request["points"][index]=retained;
                    bestPoints[index]=retained;
                }
                endpointRejected=true;
                report=scan(false); // Independently verify the retained mixture.
            }
        }
        if(rejectInvalidTrial(bestPoints,bestReport))continue;
        if(!bestReport.value("validation_pending",false) && !report.contains("error") && !report.value("cancelled",false) && unsafeScore(report)>unsafeScore(bestReport)) {

            request["points"]=bestPoints;report=bestReport;endpointRejected=true;refreshStats(report);
        } else {bestPoints=request["points"];bestReport=report;}
        if(report.contains("error") || report.value("cancelled",false)){request["points"]=bestPoints;break;}
        rememberBest();
        save();
        telemetry["processed_intervals"]=edges.size();
        telemetry["remaining_intervals"]=report.value("collision_intervals",0)+report.value("unknown_intervals",0);emit();
        if(measuredSafe(report)){finishRound();continue;}
        if(report.contains("error") || report.value("cancelled",false))break;
        // Start at each collision midpoint; rejected subsegments add samples
        // across their own range on later rounds, keeping every target fixed.
        const auto endpointReport=report;
        struct Anchor {std::size_t edge;double f;J p;std::string key,groupKey;};std::vector<Anchor> anchors;
        std::map<std::size_t,std::set<double>> scheduledTimes;
        std::set<std::string> refinedGroups;
        const auto refineGroup=[&](const std::string& key) {
            if(refinedGroups.insert(key).second)anchorRefinements[key]=anchorRefinements.value(key,0)+1;
        };
        for(const auto& range:repairRanges(report)) {
            const auto edge=range.at("edge_index").template get<std::size_t>();
            const auto a=request["points"].at(edge),b=request["points"].at(edge+1);
            const double count=std::max(1.,std::ceil((vec(b["position_m"])-vec(a["position_m"])).norm()/.001));
            const double first=range.at("start_sample").template get<double>();
            const double last=range.at("end_sample").template get<double>();
            const auto makeAnchor=[&](double f) {
            J p=a;p["point_type"]=1;
            p.erase("collision_transition_b");
            const double startTime = a.at("time_s").template get<double>();
            const double endTime = b.at("time_s").template get<double>();
            p["time_s"] = startTime + f * (endTime - startTime);
            p.erase("starts_new_segment");
            p.erase("collision_search_clearance_ceiling_m");p.erase("collision_search_clearance_m");
            const Eigen::Vector3d pos=(1.-f)*vec(a["position_m"])+f*vec(b["position_m"]);
            const Eigen::Quaterniond rot=quat(a["quaternion_xyzw"]).slerp(f,quat(b["quaternion_xyzw"]));
            p["position_m"]=xyz(pos);p["quaternion_xyzw"]=J::array({rot.x(),rot.y(),rot.z(),rot.w()});
            const auto& originalA=a.at("original_pose");
            const auto& originalB=b.at("original_pose");
            const Eigen::Vector3d originalPosition=(1.-f)*vec(originalA["position_m"])+f*vec(originalB["position_m"]);
            const Eigen::Quaterniond originalRotation=quat(originalA["quaternion_xyzw"]).slerp(f,quat(originalB["quaternion_xyzw"]));
            p["original_pose"]={{"position_m",xyz(originalPosition)},
                {"quaternion_xyzw",{originalRotation.x(),originalRotation.y(),originalRotation.z(),originalRotation.w()}}};
            p["collision_parent_edge"]=edge;
            auto& spray=p.at("spray");
            const double distance=(1.-f)*a["spray"].value("distance_mm",0.)+f*b["spray"].value("distance_mm",0.);
            // Axis and TCP are expressed in request frame. The evaluator
            // applies the same rigid frame transform to TCP and fixed target.
            spray["target_mm"]=xyz(1000.*pos+distance*(rot*vec(spray.at("axis_tool")).normalized()));
            spray["distance_mm"]=distance;spray["source_distance_mm"]=distance;
            spray["source_position_mm"]=xyz(1000.*pos);
            spray["source_quaternion_xyzw"]=p["quaternion_xyzw"];
            return p;
            };
            const auto anchorKey=[](const J& p){return J{{"pose",p["original_pose"]},{"spray",p["spray"]}}.dump();};
            const double middle=std::clamp((first+last)/(2.*count),.001,.999);
            const auto groupKey=anchorKey(makeAnchor(middle));
            // Failed old checkpoints already carry a midpoint selection limit.
            const int level=anchorRefinements.value(groupKey,0);
            anchorRefinements[groupKey]=level;
            const int available=std::max(1,int(last-first+1.));
            const int representatives=std::min(available,1+2*std::min(level,available/2));
            std::set<double> fractions;
            for(int j=0;j<representatives;++j) {
                const double sample=representatives==1?(first+last)*.5:
                    first+(last-first)*double(j)/double(representatives-1);
                fractions.insert(std::clamp(sample/count,.001,.999));
            }
            for(double f:fractions) {
                auto p=makeAnchor(f);
                const double time=p.at("time_s").template get<double>();
                if(time<=a.at("time_s").template get<double>() || time>=b.at("time_s").template get<double>() ||
                    !scheduledTimes[edge].insert(time).second)continue;
                p["collision_control_id"]=nextId++;
                const auto key=anchorKey(p);

                anchors.push_back({edge,f,p,key,groupKey});
            }
        }
        std::vector<J> anchorPoints;
        for(const auto& a:anchors)anchorPoints.push_back(a.p);
        if(!anchors.empty())telemetry["current_interval"]=anchors.front().edge;
        const auto anchorResults=searchMany(anchorPoints,stage,true,precision);
        for(std::size_t i=0;i<anchors.size();++i) {
            anchors[i].p=anchorResults[i];
            if(anchors[i].p.is_null())refineGroup(anchors[i].groupKey);
        }
        anchors.erase(std::remove_if(anchors.begin(),anchors.end(),[](const Anchor& a){return a.p.is_null();}),anchors.end());
        std::sort(anchors.begin(),anchors.end(),[](const auto& a,const auto& b){return a.edge<b.edge || (a.edge==b.edge && a.f<b.f);});
        std::vector<std::size_t> currentParents;
        const auto rebuildAnchors=[&]() {
            J points=J::array();std::vector<std::size_t> parents;
            for(std::size_t i=0;i<bestPoints.size();++i) {
                points.push_back(bestPoints[i]);
                if(i+1<bestPoints.size())parents.push_back(i);
                for(const auto& a:anchors)if(a.edge==i){points.push_back(a.p);parents.push_back(i);}
            }
            request["points"]=std::move(points);
            currentParents=parents;return parents;
        };
        const auto parents=rebuildAnchors();
        const auto anchorFallbacks=std::count_if(anchors.begin(),anchors.end(),[](const Anchor& a){return !a.p.value("collision_clearance_qualified",false);});
        report=scan(false);
        telemetry["path_validation_pending"]=false;telemetry["pending_clearance_replacements"]=0;emit();
        if(rejectInvalidTrial(bestPoints,bestReport))continue;
        if(report.contains("error") || report.value("cancelled",false)){request["points"]=bestPoints;break;}
        auto anchorBaselinePoints=bestPoints;auto anchorBaselineReport=bestReport;
        std::vector<std::size_t> anchorBaselineParents;
        if(anchorFallbacks) {
            const auto trialAnchors=anchors;const auto trialPoints=request["points"];const auto trialReport=report;
            anchors.erase(std::remove_if(anchors.begin(),anchors.end(),[](const Anchor& a){return a.p.value("collision_clearance_qualified",false);}),anchors.end());
            anchorBaselineParents=rebuildAnchors();anchorBaselinePoints=request["points"];anchorBaselineReport=scan(false);
            if(anchorBaselineReport.contains("error") || anchorBaselineReport.value("cancelled",false)){report=anchorBaselineReport;break;}
            anchors=trialAnchors;request["points"]=trialPoints;currentParents=parents;report=trialReport;refreshStats(report);
        }
        telemetry["unqualified_clearance_replacements"]=endpointFallbacks+anchorFallbacks;
        if(!report.contains("error") && !report.value("cancelled",false)) {
            const auto before=edgeUnsafeCounts(anchorBaselineReport,anchorBaselineParents),after=edgeUnsafeCounts(report,parents);
            std::set<std::size_t> rejected;
            for(const auto& a:anchors) {
                if(edgeCount(after,a.edge)>edgeCount(before,a.edge))rejected.insert(a.edge);
            }
            if(!rejected.empty()) {
                std::set<std::string> failedGroups;
                for(const auto& a:anchors)if(rejected.count(a.edge) && a.p.contains("collision_search_clearance_m"))
                {

                    failedGroups.insert(a.groupKey);
                }
                for(const auto& key:failedGroups)refineGroup(key);
                anchors.erase(std::remove_if(anchors.begin(),anchors.end(),[&](const Anchor& a){return rejected.count(a.edge)>0 && a.p.value("collision_clearance_qualified",false);}),anchors.end());
                anchorsRejected=true;rebuildAnchors();report=scan(false);
            }
        }
        if(rejectInvalidTrial(bestPoints,bestReport))continue;
        if(!anchorBaselineReport.value("validation_pending",false) && !report.contains("error") && !report.value("cancelled",false) && unsafeScore(report)>unsafeScore(anchorBaselineReport)) {
            std::set<std::string> failedGroups;
            for(const auto& a:anchors)if(a.p.contains("collision_search_clearance_m")) {

                failedGroups.insert(a.groupKey);
            }
            for(const auto& key:failedGroups)refineGroup(key);
            request["points"]=anchorBaselinePoints;report=anchorBaselineReport;currentParents=anchorBaselineParents;anchorsRejected=true;refreshStats(report);
        }
        if(report.contains("error") || report.value("cancelled",false)){request["points"]=bestPoints;break;}
        std::set<std::size_t> unresolvedInputEdges;
        for(const auto& range:report.value("unresolved_ranges",report.value("collision_ranges",J::array()))) {
            const auto edge=range.at("edge_index").template get<std::size_t>();
            unresolvedInputEdges.insert(currentParents.empty()?edge:currentParents.at(edge));
        }
        std::size_t resolvedInputEdges=0,newUnsafeInputEdges=0;
        for(auto edge:edges)if(!unresolvedInputEdges.count(edge))++resolvedInputEdges;
        for(auto edge:unresolvedInputEdges)if(!edges.count(edge))++newUnsafeInputEdges;
        history.push_back({{"round",round},{"search_pass",precision?"precision":"standard"},{"phase","full_interval_repair"},{"validation_pending",false},
            {"endpoint_clearance_replacements",endpointFallbacks},{"anchor_clearance_replacements",anchorFallbacks},
            {"helper_search_points",anchorPoints.size()},{"intervals_after_endpoints",endpointReport.value("collision_intervals",0)},
            {"unresolved_input_intervals",unresolvedInputEdges.size()},
            {"resolved_input_intervals",resolvedInputEdges},{"newly_unsafe_input_intervals",newUnsafeInputEdges},
            {"collision_samples_before",roundStartReport.value("collision_samples",0)},
            {"physical_collision_samples_before",roundStartReport.value("physical_collision_samples",0)},
            {"clearance_violation_samples_before",roundStartReport.value("clearance_violation_samples",0)},
            {"physical_collision_samples",report.value("physical_collision_samples",0)},
            {"clearance_violation_samples",report.value("clearance_violation_samples",0)},
            {"inserted",request["points"].size()-bestPoints.size()},
            {"intervals_before",edges.size()},{"searched_endpoints",endpoints.size()},
            {"endpoint_candidate_rejected",endpointRejected},{"anchor_candidates_rejected",anchorsRejected},
            {"collision_intervals",report.value("collision_intervals",0)},{"collision_samples",report.value("collision_samples",0)},
            {"ik_failed_samples",report.value("ik_failed_samples",0)}});
        if(clearanceEnabled && round>strictClearanceRounds)
            history.back()["clearance_fallback_floor_m"]=intervalFallbackFloor;
        telemetry["processed_intervals"]=edges.size();
        const double total=std::max(1.,double(request["points"].size()-1));
        telemetry["verified_safe_interval_fraction"]=std::clamp(report.value("safe_intervals",0)/total,0.,1.);emit();
        finishRound();
    }
    const bool recoveredBest=!stopped() && !bestValidation.is_null();
    if(recoveredBest && (report.contains("error") || unsafeScore(report)>unsafeScore(bestValidation))) {
        request["points"]=std::move(bestValidatedPoints);
        report=std::move(bestValidation);
    }
    const auto optimizationScan=report;
    bool reviewCompleted=false;
    if(!stopped() && !report.contains("error") && !report.value("cancelled",false)) {
        rws_native_planning::detail::applyCntReviewExportSettings(request);
        report=scan(true);
        if(!stopped() && !report.contains("error") && !report.value("cancelled",false) &&
            report.value("physical_collision_samples",0)>0 && report.contains("edge_safety_metrics")) {
            telemetry["stage"]="cnt_candidate_repair";
            emit();
            report=rws_native_planning::detail::retryCntEndpointPairs(request,posePools,std::move(report),evaluate,
                [&](const J& trial,int remainingIntervals) {
                    telemetry["final_candidate_retry"]=trial;
                    telemetry["collision_intervals"]=remainingIntervals;
                    emit();
                },cancelled);
        }
        reviewCompleted=!stopped() && !report.contains("error") && !report.value("cancelled",false) &&
            report.value("unknown_samples",1)==0 && report.value("ik_failed_samples",1)==0;
        if(reviewCompleted && measuredSafe(report)) {
            auto control=rws_native_planning::detail::collisionWorkflowComputeRequest(request);
            control["native_interval_scan"]=false;
            report["final_control_report"]=evaluate(control);
        }
        report["optimization_scan"]={{"collision_intervals",optimizationScan.value("collision_intervals",0)},
            {"collision_samples",optimizationScan.value("collision_samples",0)},
            {"clearance_violation_samples",optimizationScan.value("clearance_violation_samples",0)}};
    }
    const bool qualified=reviewCompleted && measuredSafe(report);
    const bool bestAvailable=reviewCompleted && !qualified;
    report["success"]=qualified;
    report["final_review_passed"]=qualified;
    report["final_review_completed"]=reviewCompleted;
    report["cancelled"]=stopped();
    report["outcome"]=qualified?"qualified":bestAvailable?"best_available":stopped()?"cancelled":"unresolved";
    report["search_finished"]=reviewCompleted;
    if(reviewCompleted) {
        report.erase("failure_reason");
        report["completion_message"]="Optimization complete; best available trajectory retained";
    }
    if(!report["success"].template get<bool>() && !reviewCompleted && !report.contains("failure_reason"))
        report["failure_reason"]=report.value("error",stopped()?std::string("Collision repair cancelled; trajectory remains unqualified"):
            std::string("Interval collision repair exhausted ")+std::to_string(budget)+" rounds; unresolved trajectory remains unqualified");
    report["candidate_selection_policy"]=rws_native_planning::detail::collisionPoseSelectionDescription(minimumClearance,directScoring);
    report["interval_search_policy"]=rws_native_planning::detail::intervalSearchPolicy;
    if(request.contains("transition_forward_axis"))report["transition_forward_axis"]=request.at("transition_forward_axis");
    if(request.contains("collision_pair_keys"))report["collision_pair_keys"]=request.at("collision_pair_keys");
    report["interval_round_limit"]=rws_native_planning::detail::maximumIntervalRepairRounds;
    report["workflow_policy_version"]=2;report["point_search_round_budget"]=controlBudget;report["interval_repair_round_budget"]=budget;
    report["transition_b_controls"] = transitionBControls;
    for(const auto* key:{"precision_search_enabled","precision_control_round_budget","precision_interval_round_budget",
        "control_rounds_completed","interval_rounds_completed","precision_control_rounds_completed","precision_interval_rounds_completed"})
        report[key]=telemetry.at(key);
    report["repair_history"]=history;report["repaired_request"]=request;
    report["collision_workflow"]=true;report["joint_jump_limits_evaluated"]=false;
    report["validation_scope"]=report.value("validation_pending",false)?
        "clearance_updates_pending; current_intervals_not_revalidated":
        report.value("sampling_mode",std::string())=="cnt_v2" ? "cnt_v2_4ms_sampled_IK_FK_BVH_collision_only" :
        "independent_1mm_cartesian_IK_FK_limits_BVH; continuity_and_controller_blending_not_certified";
    telemetry["complete"]=reviewCompleted;telemetry["stage"]=qualified?"complete":bestAvailable?"best_available":"unresolved";
    telemetry["search_finished"]=report["search_finished"];
    if(report["success"].template get<bool>()) {
        telemetry["repair_fraction"]=telemetry["final_fraction"]=1.;
        telemetry["remaining_intervals"]=0;
    }
    telemetry.erase("final_candidate_retry");
    refreshStats(report);save();
    report["repaired_request"]=request;
    report["repaired_request"]["collision_workflow_state"]=std::move(state);
    return report;
}

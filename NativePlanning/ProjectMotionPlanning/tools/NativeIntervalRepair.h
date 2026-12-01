#pragma once
#include <Eigen/Geometry>
#include "../src/IntervalSearchPolicy.h"
#include "../src/CandidatePosePool.h"
#include "../src/CandidateSafetyStatus.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

// Native orchestration: every interpolant, spherical search, IK and BVH query
// stays in this process. The caller supplies the unchanged production evaluator.
template<class Evaluate>
nlohmann::json repairNativeIntervals(nlohmann::json request, Evaluate&& evaluate)
{
    using J=nlohmann::json;
    const auto vector=[](const J& a) { return Eigen::Vector3d(a[0].get<double>(),a[1].get<double>(),a[2].get<double>()); };
    const auto rotation=[](const J& a) { return Eigen::Quaterniond(a[3].get<double>(),a[0].get<double>(),a[1].get<double>(),a[2].get<double>()).normalized(); };
    const auto array=[](const Eigen::Vector3d& a) { return J::array({a.x(),a.y(),a.z()}); };
    const int rounds=std::min(rws_native_planning::detail::intervalSphericalSearchRounds,
        rws_native_planning::detail::intervalRepairBudget(request.value("interval_repair_rounds",rws_native_planning::detail::intervalSphericalSearchRounds)));
    const double distanceCap=request.value("spray_distance_adjustment_range_mm",0.);
    rws_native_planning::detail::intervalDistanceAdjustment(1,distanceCap);
    request["interval_repair_rounds"]=rounds;
    request.erase("repair_collision_intervals");
    request["native_gpu_ik"]=true;
    request["native_interval_scan"]=true;
    request["single_point_coverage"]=false;
    request["control_points_only"]=true;
    request["independent_points_only"]=true;
    request["return_candidates"]=true;
    request["optimize_avoidance"]=false;
    request["sparse_collision_only"]=true;
    request["point_search_attempts"]=0;
    request["interval_spacing_m"]=0.001;
    for(const auto* key:{"point_search_initial_seeds","point_search_previous_joints","point_search_source_indices",
        "point_search_original_distances_m","point_search_min_distances_m","point_search_max_distances_m",
        "transition_centers","transition_axis_ranges_mm"}) request.erase(key);
    for(auto& point:request["points"]) {
        if(!point.contains("original_pose"))
            point["original_pose"]={{"position_m",point["position_m"]},{"quaternion_xyzw",point["quaternion_xyzw"]}};
    }
    J history=J::array(),report;
    for(int round=0;round<=rounds;++round) {
        // Times are ordering labels; the output is a geometric, sampled path.
        for(std::size_t i=0;i<request["points"].size();++i)request["points"][i]["time_s"]=double(i);
        report=evaluate(request);
        if(request.value("require_joint_replay",false) && report.value("success",false) && report.contains("joint_samples")) {
            J replay=request;
            replay["native_interval_scan"]=false;
            replay["control_points_only"]=false;
            replay["independent_points_only"]=false;
            replay["sparse_collision_only"]=false;
            replay["return_candidates"]=false;
            replay["interior_path_policy"]="endpoint_defined_v1";
            replay["validate_joint_points"]=report["joint_samples"];
            const auto verified=evaluate(replay);
            report["joint_replay_success"]=verified.value("success",false);
            report["joint_replay_diagnostics"]=verified.value("diagnostics",J::array());
            if(verified.contains("error"))report["joint_replay_error"]=verified["error"];
            report["success"]=verified.value("success",false);
            report["verified_joint_points"]=report["joint_samples"];
            const bool branchConflict=std::any_of(report["joint_replay_diagnostics"].begin(),report["joint_replay_diagnostics"].end(),
                [](const auto& d){const auto code=d.value("code",std::string());return code=="joint_delta_limit" || code=="joint_velocity_limit";});
            const int seedCount=request.value("interval_ik_seed_count",2);
            if(!verified.value("success",false) && branchConflict && seedCount<64 && round<rounds) {
                request["interval_ik_seed_count"]=std::min(64,seedCount*4);
                history.push_back({{"round",round},{"joint_replay_success",false},
                    {"next_ik_seed_count",request["interval_ik_seed_count"]}});
                continue;
            }
            if(!verified.value("success",false) && request["interval_spacing_m"].get<double>()>.0000625) {
                // A joint segment can enter geometry between two clear TCP
                // samples. Tighten sampling and search that newly exposed
                // region; never publish the failed exact replay as success.
                request["interval_spacing_m"]=.5*request["interval_spacing_m"].get<double>();
                history.push_back({{"round",round},{"joint_replay_success",false},
                    {"next_spacing_m",request["interval_spacing_m"]}});
                if(round<rounds)continue;
            }
        }
        history.push_back({{"round",round},{"dense_points",report.value("dense_points",0)},
            {"collision_ranges",report.value("collision_ranges",J::array())},{"success",report.value("success",false)}});
        if(report.contains("error") || report.value("cancelled",false) || report.value("success",false) ||
           report.value("unknown_intervals",0)>0 || round==rounds)break;
        J search=request; search["points"]=J::array();
        search["native_interval_scan"]=false;
        search["single_point_coverage"]=true;
        search["collision_endpoint_coverage_only"]=true;
        search["compact_transport"]=false;
        rws_native_planning::detail::applyIntervalSearchStage(search,round+1,distanceCap);
        search["minimum_clearance_enabled"]=request.value("minimum_clearance_enabled",false);
        const bool directScoring=rws_native_planning::detail::usesDirectPoseScoring(request);
        const double minimumClearance=search.value("minimum_clearance_enabled",false)?request.value("minimum_clearance_m",0.):0.;
        search["minimum_clearance_m"]=minimumClearance;
        search["retain_clearance_fallback"]=true;
        search["point_search_min_distances_m"]=J::array();
        search["point_search_max_distances_m"]=J::array();
        struct Anchor { std::size_t edge; double fraction; J point; };
        std::vector<Anchor> anchors;
        for(const auto& range:report.value("collision_ranges",J::array())) {
            const auto edge=range.at("edge_index").get<std::size_t>();
            const auto& a=request["points"].at(edge); const auto& b=request["points"].at(edge+1);
            const double count=std::max(1.,std::ceil((vector(b["position_m"])-vector(a["position_m"])).norm()/request["interval_spacing_m"].get<double>()));
            const double f=std::clamp((range.at("start_sample").get<double>()+range.at("end_sample").get<double>())/(2.*count),.05,.95);
            J p=a;
            const Eigen::Vector3d xyz=(1.-f)*vector(a["position_m"])+f*vector(b["position_m"]);
            const Eigen::Quaterniond q=rotation(a["quaternion_xyzw"]).slerp(f,rotation(b["quaternion_xyzw"]));
            p["position_m"]=array(xyz); p["quaternion_xyzw"]=J::array({q.x(),q.y(),q.z(),q.w()});
            const auto& originalA=a.at("original_pose");
            const auto& originalB=b.at("original_pose");
            const Eigen::Vector3d originalPosition=(1.-f)*vector(originalA["position_m"])+f*vector(originalB["position_m"]);
            const Eigen::Quaterniond originalRotation=rotation(originalA["quaternion_xyzw"]).slerp(f,rotation(originalB["quaternion_xyzw"]));
            p["original_pose"]={{"position_m",array(originalPosition)},
                {"quaternion_xyzw",{originalRotation.x(),originalRotation.y(),originalRotation.z(),originalRotation.w()}}};
            p["time_s"]=double(anchors.size());
            const double da=a.contains("spray")?a["spray"].value("distance_mm",50.)*.001:.05;
            const double db=b.contains("spray")?b["spray"].value("distance_mm",50.)*.001:da;
            const double d=(1.-f)*da+f*db;
            if(p.contains("spray")) {
                auto& s=p["spray"];
                Eigen::Vector3d target;
                if(request.value("derive_interpolated_spray_targets",false))target=xyz+d*(q*vector(s.at("axis_tool")));
                else target=.001*((1.-f)*vector(a["spray"].at("target_mm"))+f*vector(b["spray"].at("target_mm")));
                s["target_mm"]=array(1000.*target);
                s["distance_mm"]=1000.*d;s["source_distance_mm"]=1000.*d;
                const Eigen::Vector3d seed=target-d*(q*vector(s.at("axis_tool")).normalized());
                p["position_m"]=array(seed);
                s["source_position_mm"]=array(1000.*seed);s["source_quaternion_xyzw"]=p["quaternion_xyzw"];
                s["original_tcp_position_mm"]=array(1000.*originalPosition);
                s["original_tcp_quaternion_xyzw"]=p["original_pose"]["quaternion_xyzw"];
            }
            p.erase("transition_center_m");
            search["points"].push_back(p);
            const auto bounds=rws_native_planning::detail::intervalDistanceBounds(1000.*d,distanceCap,round+1);
            search["point_search_min_distances_m"].push_back(bounds.first);
            search["point_search_max_distances_m"].push_back(bounds.second);
            anchors.push_back({edge,f,p});
        }
        if(anchors.empty())break;
        const auto searched=evaluate(search);
        if(searched.contains("error")){report["repair_search_error"]=searched;break;}
        for(auto& anchor:anchors)anchor.point=J();
        std::size_t accepted=0;
        for(const auto& layer:searched.value("candidate_layers",J::array())) {
            const auto index=layer.at("point_index").get<std::size_t>();
            if(index>=anchors.size())continue;
            J best;
            rws_native_planning::detail::CollisionPoseRank bestRank;
            auto& anchor=anchors[index];
            const auto& reference=search["points"][index];
            std::vector<std::pair<const J*,rws_native_planning::detail::CollisionPoseRank>> ranked;
            rws_native_planning::detail::QualifiedMovementRange tcpRange;
            for(const auto& c:layer.at("candidates")) {
                if(!c.value("ik_valid",false) || !c.contains("native_fk_tcp_pose") ||
                   !c.contains("min_distance_m") || !c["min_distance_m"].is_number())continue;
                const auto& pose=c["native_fk_tcp_pose"];
                const double clearance=c["min_distance_m"].get<double>();
                const auto reason=c.value("rejection",std::string());
                const bool qualified=c.value("valid",false) && reason.empty() &&
                    (!search.value("minimum_clearance_enabled",false) || clearance>minimumClearance);
                if(!qualified && !rws_native_planning::detail::clearanceOnlyRejection(reason,clearance))continue;
                const auto rank=rws_native_planning::detail::collisionPoseRank(qualified,clearance,minimumClearance,
                    (vector(pose["position_m"])-vector(reference["original_pose"]["position_m"])).norm(),
                    rotation(pose["quaternion_xyzw"]).angularDistance(rotation(reference["original_pose"]["quaternion_xyzw"])),
                    reference.contains("spray")?rws_native_planning::detail::sprayDeltaM(reference,
                        rws_native_planning::detail::candidateSprayMm(c,reference.at("spray"),pose)):std::nullopt,directScoring);
                tcpRange.include(rank);
                ranked.emplace_back(&c,rank);
            }
            for(auto& [candidate,rank]:ranked) {
                rws_native_planning::detail::scoreQualifiedPose(rank,tcpRange);
                if(rws_native_planning::detail::betterCollisionPose(rank,bestRank)){best=*candidate;bestRank=rank;}
            }
            if(best.is_null()){anchor.point=J();continue;}
            anchor.point=reference;
            const auto& pose=best["native_fk_tcp_pose"];
            auto& p=anchor.point; p["position_m"]=pose["position_m"];p["quaternion_xyzw"]=pose["quaternion_xyzw"];
            p["collision_selection"]=bestRank.json();
            p["collision_search_clearance_m"]=bestRank.clearance;
            p["collision_clearance_qualified"]=bestRank.qualified;
            p["collision_clearance_status"]=bestRank.qualified?"qualified":"clearance_insufficient";
            if(p.contains("spray")) {
                auto& s=p["spray"];
                const double d=rws_native_planning::detail::candidateSprayMm(best,s,p);
                s["distance_mm"]=d;
            }
            ++accepted;
        }
        history.back()["searched_anchors"]=anchors.size(); history.back()["accepted_anchors"]=accepted;
        if(!accepted)continue;
        J points=J::array();
        for(std::size_t edge=0;edge<request["points"].size();++edge) {
            points.push_back(request["points"][edge]);
            for(const auto& anchor:anchors)if(anchor.edge==edge && !anchor.point.is_null())points.push_back(anchor.point);
        }
        request["points"]=std::move(points);
    }
    report["interval_repair_round_budget"]=rounds;
    report["interval_search_policy"]=rws_native_planning::detail::intervalSearchPolicy;
    const bool budgetExhausted=!report.value("success",false) && !report.value("cancelled",false) && !report.contains("error") && !report.contains("repair_search_error") && !history.empty() && history.back().value("round",0)>=rounds;
    if(budgetExhausted) {
        report.erase("failure_reason");report["outcome"]="best_available";
        report["search_finished"]=true;report["termination_reason"]="interval_round_budget_exhausted";
    }
    if(!report.value("success",false) && !budgetExhausted && !report.contains("failure_reason")) {
        const int lastRound=history.empty()?0:history.back().value("round",0);
        report["failure_reason"]=report.value("error",report.value("cancelled",false)?std::string("Interval repair cancelled"):
            report.value("unknown_intervals",0)>0?std::string("Interval detection remains unknown"):
            lastRound>=rounds?std::string("Interval collision repair exhausted ")+std::to_string(rounds)+" rounds; trajectory remains unqualified":
            std::string("No repairable collision anchors; trajectory remains unqualified"));
    }
    report["repair_history"]=history;
    report["repaired_request"]=request;
    report["joint_jump_limits_evaluated"]=request.value("require_joint_replay",false);
    report["validation_scope"]=request.value("require_joint_replay",false)
        ? "1mm_cartesian_samples_with_real_IK_and_BVH; exact_joint_path_fresh_scene_replay_required; controller_dynamics_not_certified"
        : "cartesian_samples_at_most_1mm_with_real_IK_and_BVH; joint_jump_limits_not_evaluated";
    return report;
}

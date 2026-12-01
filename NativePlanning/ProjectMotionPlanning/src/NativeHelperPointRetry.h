#pragma once

#include "CandidatePosePool.h"
#include "CollisionWorkflowPayload.h"
#include <set>
#include <vector>

namespace rws_native_planning::detail {

inline PoseJson highestClearancePose(const PoseJson& point, const PoseJson& pools, double minimum) {
    auto best = point;
    double bestGap = point.value("collision_search_clearance_m", minimum);
    const auto pool = pools.find(point.at("collision_control_id").dump());
    if (pool == pools.end()) return best;
    for (const auto& entry : *pool) {
        if (entry.value("state", std::string()) != "safe") continue;
        const auto& pose = entry.at("point");
        if (pose.value("spray", PoseJson::object()).value("target_mm", PoseJson()) != point.at("spray").at("target_mm")) continue;
        for (const auto& configuration : entry.at("configurations")) {
            if (!configuration.value("valid", false) || !configuration.value("ik_valid", false)) continue;
            const auto gap = configuration.value("min_distance_m", PoseJson());
            if (!gap.is_number() || !std::isfinite(gap.get<double>()) || gap.get<double>() <= std::max(bestGap, minimum)) continue;
            bestGap = gap.get<double>();
            best["position_m"] = pose.at("position_m");
            best["quaternion_xyzw"] = pose.at("quaternion_xyzw");
            best["spray"]["distance_mm"] = pose.at("spray").at("distance_mm");
            best["collision_search_clearance_m"] = bestGap;
            if (entry.contains("ranking")) best["collision_selection"] = entry.at("ranking");
            else best.erase("collision_selection");
            best.erase("robot_solution");
        }
    }
    return best;
}

template<class Evaluate>
PoseJson retryUnqualifiedHelperPoints(const PoseJson& request, const PoseJson& pools,
    const std::set<std::size_t>& badEdges, double minimum, Evaluate&& evaluate,
    PoseJson& changes) {
    const auto& points = request.at("points");
    using Trial = std::pair<std::size_t, PoseJson>;
    struct Group {
        std::size_t center;
        std::vector<Trial> trials;
    };
    std::vector<Group> groups;
    auto batch = collisionWorkflowComputeRequest(request, false);
    auto& samples = batch["points"] = PoseJson::array();
    auto& starts = batch["interval_trial_starts"] = PoseJson::array();
    std::size_t nextFirst = 0;
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        const auto& center = points[i];
        if (!center.contains("collision_parent_edge") || center["collision_parent_edge"].is_null() ||
            center.value("collision_clearance_status", std::string()) != "clearance_insufficient" ||
            (!badEdges.count(i - 1) && !badEdges.count(i))) continue;
        const auto& a = points[i - 1];
        const auto& b = points[i + 1];
        if (!a.value("collision_clearance_qualified", false) || !b.value("collision_clearance_qualified", false) ||
            a.value("starts_new_segment", false) || center.value("starts_new_segment", false) ||
            b.value("starts_new_segment", false)) continue;
        const auto first = i > 1 ? i - 2 : 0;
        const auto last = std::min(i + 2, points.size() - 1);
        if (first < nextFirst || points[last].value("starts_new_segment", false)) continue;
        nextFirst = last + 1;
        auto& group = groups.emplace_back(Group{i, {}});
        const auto bestA = highestClearancePose(a, pools, minimum);
        const auto bestB = highestClearancePose(b, pools, minimum);
        const auto addTrial = [&](bool replaceEndpoints, bool removeCenter) {
            PoseJson local = PoseJson::array();
            for (auto j = first; j <= last; ++j) {
                if (removeCenter && j == i) continue;
                if (replaceEndpoints && j == i - 1) local.push_back(bestA);
                else if (replaceEndpoints && j == i + 1) local.push_back(bestB);
                else local.push_back(points[j]);
            }
            const auto offset = samples.size();
            if (offset) starts.push_back(offset);
            for (auto point : local) {
                point["time_s"] = double(samples.size());
                point["point_type"] = 1;
                samples.push_back(std::move(point));
            }
            group.trials.emplace_back(offset, std::move(local));
        };
        if (bestA != a || bestB != b) {
            addTrial(true, false);
            addTrial(true, true);
        }
        addTrial(false, true);
    }
    if (groups.empty()) return {};
    batch["native_interval_scan"] = true;
    batch["candidate_pool_retry_trial_batch"] = true;
    batch["turn_segment_starts"] = PoseJson::array();
    auto checked = evaluate(batch);
    if (checked.contains("error") || checked.value("cancelled", false)) return {};
    const auto metrics = checked.value("edge_safety_metrics", PoseJson::array());
    if (metrics.size() + 1 != samples.size()) return {};
    auto updated = points;
    for (auto group = groups.rbegin(); group != groups.rend(); ++group) {
        for (const auto& [offset, local] : group->trials) {
            const auto goodEdge = [minimum](const PoseJson& edge) {
                const auto gap = edge.value("minimum_collision_free_clearance_m", PoseJson());
                return gap.is_number() && gap.get<double>() > minimum &&
                    edge.value("physical_collision_samples", 1) == 0 && edge.value("clearance_violation_samples", 1) == 0 &&
                    edge.value("ik_failed_samples", 1) == 0 && edge.value("unknown_samples", 1) == 0;
            };
            if (!std::all_of(metrics.begin() + offset, metrics.begin() + offset + local.size() - 1, goodEdge)) continue;
            const auto center = group->center;
            const auto first = center > 1 ? center - 2 : 0;
            const auto last = std::min(center + 2, points.size() - 1);
            const bool removed = local.size() < last - first + 1;
            updated.erase(updated.begin() + first, updated.begin() + last + 1);
            updated.insert(updated.begin() + first, local.begin(), local.end());
            changes.push_back({{"control_id", points[center].at("collision_control_id")}, {"removed", removed}});
            break;
        }
    }
    return changes.empty() ? PoseJson() : updated;
}

}

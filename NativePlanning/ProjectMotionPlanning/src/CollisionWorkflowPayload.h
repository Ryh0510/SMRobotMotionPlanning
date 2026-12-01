#pragma once
#include <nlohmann/json.hpp>

namespace rws_native_planning::detail {
// Candidate archives and resumable state are outputs, not search inputs. In
// particular they must never be embedded in every exact-input cache key.
inline nlohmann::json collisionWorkflowComputeRequest(const nlohmann::json& request, bool includePoints=true)
{
    nlohmann::json result=nlohmann::json::object();
    for(auto it=request.begin();it!=request.end();++it) {
        const auto& key=it.key();
        if(!includePoints && key=="points")continue;
        if(key=="collision_workflow_state" || key=="candidate_layers" || key=="transition_forward_axis" || key=="precision_search_enabled" ||
           key=="candidate_format" || key=="candidate_format_version" || key=="safe_pose_limit")continue;
        result[key]=it.value();
    }
    return result;
}
}

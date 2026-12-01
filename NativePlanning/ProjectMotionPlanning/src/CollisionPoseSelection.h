#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <nlohmann/json.hpp>
namespace rws_native_planning::detail {
inline constexpr const char* collisionPoseSelectionPolicy="weighted_pose_clearance_combined_unclipped_v7";
inline constexpr const char* directPoseSelectionPolicy="direct_weighted_pose_v2";
inline bool usesDirectPoseScoring(const nlohmann::json& request) {
    const auto method=request.value("pose_scoring",std::string("production"));
    if(method=="production")return false;
    if(method=="direct")return true;
    throw std::invalid_argument("Unknown pose_scoring: "+method);
}
inline const char* poseSelectionPolicy(bool direct) {
    return direct?directPoseSelectionPolicy:collisionPoseSelectionPolicy;
}
struct CollisionPoseWeights {
    double clearance, tcp, orientation;
    nlohmann::json json() const {
        return {{"clearance",clearance},{"tcp",tcp},{"orientation",orientation}};
    }
};
inline constexpr CollisionPoseWeights qualifiedPoseWeights{.10,.60,.30};
inline constexpr CollisionPoseWeights fallbackPoseWeights{.70,.15,.15};
inline constexpr double sprayChangeWeight=.35, sprayTcpWeight=.25;
inline constexpr double sprayChangeScale=.005, sprayTcpScale=.030;
inline constexpr double fallbackTcpScale=.010;
inline constexpr double collisionOrientationScale=3.14159265358979323846/18.;
struct CollisionPoseRank {
    bool direct=false,valid=false,qualified=false;
    double clearance=0.,tcpDelta=0.,orientationDelta=0.;
    double clearanceReward=0.,tcpCost=0.,orientationCost=0.;
    std::optional<double> sprayDelta;
    double movementDelta() const {return sprayDelta.value_or(tcpDelta);}
    double score=-std::numeric_limits<double>::infinity();
    nlohmann::json json() const {
        nlohmann::json result={{"policy",poseSelectionPolicy(direct)},{"qualified",qualified},
            {"selection_mode",!qualified?"weighted_unqualified_70_15_15":sprayDelta && direct?"direct_weighted":sprayDelta?"combined_spray35_tcp25_orientation30_clearance10":"weighted_10_60_30"},
            {"clearance_m",clearance},{"tcp_delta_m",tcpDelta},{"orientation_delta_rad",orientationDelta},
            {"clearance_reward",clearanceReward},{"orientation_cost",orientationCost},{"score",score}};
        result["tcp_cost"]=tcpCost;
        if(qualified && sprayDelta && !direct)result["spray_distance_cost"]=*sprayDelta/sprayChangeScale;
        if(sprayDelta)result["spray_distance_delta_m"]=*sprayDelta;
        return result;
    }
};
inline double collisionNormalizedTerm(double value,double scale) {
    return value>scale?1./(1.+scale/value):value/(value+scale);
}
struct QualifiedMovementRange {
    double low=std::numeric_limits<double>::infinity(), high=0.;
    void include(const CollisionPoseRank& rank) {
        if(rank.valid && rank.qualified) {
            low=std::min(low,rank.movementDelta());
            high=std::max(high,rank.movementDelta());
        }
    }
    double cost(double delta) const {
        return high-low>1e-9 ? std::clamp((delta-low)/(high-low),0.,1.) : 0.;
    }
};
inline void scoreQualifiedPose(CollisionPoseRank& rank,const QualifiedMovementRange& range) {
    if(!rank.valid || !rank.qualified)return;
    if(rank.sprayDelta) {
        if(rank.direct) {
            // Millimetres and degrees. Negate the penalty so all callers maximize score.
            rank.tcpCost=1000.*rank.tcpDelta;
            rank.orientationCost=rank.orientationDelta*10./collisionOrientationScale;
            rank.clearanceReward=1000.*rank.clearance;
            rank.score=qualifiedPoseWeights.clearance*rank.clearanceReward-
                sprayChangeWeight*1000.*(*rank.sprayDelta)-sprayTcpWeight*rank.tcpCost-
                qualifiedPoseWeights.orientation*rank.orientationCost;
            return;
        }
        rank.tcpCost=rank.tcpDelta/sprayTcpScale;
        rank.score=sprayChangeWeight*(1.-*rank.sprayDelta/sprayChangeScale)+
            sprayTcpWeight*(1.-rank.tcpCost)+qualifiedPoseWeights.orientation*(1.-rank.orientationCost)+
            qualifiedPoseWeights.clearance*rank.clearanceReward;
        return;
    }
    rank.tcpCost=range.cost(rank.movementDelta());
    rank.score=qualifiedPoseWeights.clearance*rank.clearanceReward+
        qualifiedPoseWeights.tcp*(1.-rank.tcpCost)+qualifiedPoseWeights.orientation*(1.-rank.orientationCost);
}
inline CollisionPoseRank collisionPoseRank(bool qualified,double gap,double minimum,double tcpDelta,double orientationDelta,std::optional<double> sprayDelta=std::nullopt,bool direct=false) {
    CollisionPoseRank r;
    if(!std::isfinite(gap) || gap<0. || !std::isfinite(minimum) || minimum<0. ||
        !std::isfinite(tcpDelta) || tcpDelta<0. || !std::isfinite(orientationDelta) || orientationDelta<0. ||
        (qualified && minimum>0. && !(gap>minimum)))return r;
    if(sprayDelta && (!std::isfinite(*sprayDelta) || *sprayDelta<0.))return r;
    // Match the archived comparison precision (0.001 mm) across sampled and FK-derived distances.
    if(sprayDelta)r.sprayDelta=std::round(*sprayDelta*1e6)/1e6;
    r.direct=direct;
    r.valid=true;r.qualified=qualified;r.clearance=gap;r.tcpDelta=tcpDelta;r.orientationDelta=orientationDelta;
    r.clearanceReward=qualified
        ? collisionNormalizedTerm(std::max(0.,gap-minimum),std::max(.001,minimum))
        : (minimum>0. ? std::clamp(gap/minimum,0.,1.) : 0.);
    r.tcpCost=qualified?0.:collisionNormalizedTerm(tcpDelta,fallbackTcpScale);
    r.orientationCost=collisionNormalizedTerm(orientationDelta,collisionOrientationScale);
    const auto weights=qualified?qualifiedPoseWeights:fallbackPoseWeights;
    r.score=weights.clearance*r.clearanceReward+weights.tcp*(1.-r.tcpCost)+
        weights.orientation*(1.-r.orientationCost);
    if(qualified && sprayDelta)scoreQualifiedPose(r,{});
    return r;
}
inline bool betterCollisionPose(const CollisionPoseRank& a,const CollisionPoseRank& b) {
    if(!a.valid)return false;
    if(!b.valid)return true;
    if(a.qualified!=b.qualified)return a.qualified;
    if(a.score!=b.score)return a.score>b.score;
    if(!a.qualified && a.clearance!=b.clearance)return a.clearance>b.clearance;
    if(a.qualified && a.movementDelta()!=b.movementDelta())return a.movementDelta()<b.movementDelta();
    if(a.tcpDelta!=b.tcpDelta)return a.tcpDelta<b.tcpDelta;
    if(a.orientationDelta!=b.orientationDelta)return a.orientationDelta<b.orientationDelta;
    return a.clearance>b.clearance;
}
inline nlohmann::json collisionPoseSelectionDescription(double minimum,bool direct=false) {
    if(direct)return {{"id",directPoseSelectionPolicy},{"pose_scoring","direct"},
        {"weights",{{"spray_distance_change",sprayChangeWeight},{"tcp",sprayTcpWeight},{"orientation",qualifiedPoseWeights.orientation},{"clearance",qualifiedPoseWeights.clearance}}},
        {"score","negative_linear_penalty_mm_deg"},{"fallback_weights",fallbackPoseWeights.json()}};
    return {{"id",collisionPoseSelectionPolicy},{"weights",{{"clearance",qualifiedPoseWeights.clearance},{"spray_distance_change",sprayChangeWeight},{"tcp",sprayTcpWeight},{"orientation",qualifiedPoseWeights.orientation}}},{"fallback_weights",fallbackPoseWeights.json()},
        {"clearance_scale_m",std::max(.001,minimum)},{"qualified_movement_normalization","fixed_linear_unclipped"},{"spray_distance_scale_m",sprayChangeScale},{"tcp_scale_m",sprayTcpScale},{"non_spray_tcp_normalization","per_point_min_max_linear"},{"fallback_tcp_scale_m",fallbackTcpScale},
        {"orientation_scale_rad",collisionOrientationScale},{"reference","immutable_original_pose"},
        {"normalization","x/(x+scale)"},{"clearance_input","max(0,measured_clearance-page_minimum)"},
        {"fallback_clearance_input","clamp(measured_clearance/page_minimum,0,1)"},
        {"fallback","weighted_measured_collision_free_clearance; remains_unqualified"}};
}
}

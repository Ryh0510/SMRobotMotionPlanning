#pragma once
#include "TrajectoryOptimizationPolicy.h"
#include "CollisionPoseSelection.h"
#include <Eigen/Geometry>
namespace rws_native_planning::detail {
using PoseJson=nlohmann::json;
inline Eigen::Vector3d poolPosition(const PoseJson& p){const auto& a=p.at("position_m");return {a.at(0).get<double>(),a.at(1).get<double>(),a.at(2).get<double>()};}
inline Eigen::Quaterniond poolRotation(const PoseJson& p){const auto& a=p.at("quaternion_xyzw");return {a.at(3).get<double>(),a.at(0).get<double>(),a.at(1).get<double>(),a.at(2).get<double>()};}
// Older archives only stored an unsigned length. Recover the sign along the saved tool axis.
inline double projectedSprayMm(const PoseJson& spray,const PoseJson& pose) {
    const auto target=spray.at("target_mm").get<std::array<double,3>>();
    const auto axis=spray.at("axis_tool").get<std::array<double,3>>();
    return (Eigen::Vector3d(target.data())-1000.*poolPosition(pose)).dot(
        poolRotation(pose)*Eigen::Vector3d(axis.data()).normalized());
}
inline double candidateSprayMm(const PoseJson& c,const PoseJson& spray,const PoseJson& pose) {
    if(c.contains("sampled_spray_distance_mm"))return c.at("sampled_spray_distance_mm").get<double>();
    return projectedSprayMm(spray,pose);
}
inline std::optional<double> sprayDeltaM(const PoseJson& original,double distanceMm) {
    if(!original.contains("spray"))return std::nullopt;
    const auto& spray=original.at("spray");
    return .001*std::abs(distanceMm-spray.value("source_distance_mm",spray.at("distance_mm").get<double>()));
}
inline PoseJson originalPoseEntry(PoseJson p) {
    if(p.contains("original_pose")){p["position_m"]=p["original_pose"]["position_m"];p["quaternion_xyzw"]=p["original_pose"]["quaternion_xyzw"];}
    if(p.contains("original_pose") && p.contains("spray") && p["spray"].contains("target_mm")) {
        auto& spray=p["spray"];
        spray["distance_mm"]=spray.contains("source_distance_mm")?spray.at("source_distance_mm").get<double>():projectedSprayMm(spray,p);
    }
    p["cnt"]=optimizationCnt(p);
    return {{"original",true},{"point",p},{"state","unknown"},{"configurations",PoseJson::array()}};
}
inline void sortRankedCandidatePoses(PoseJson& poses) {
    QualifiedMovementRange range;
    for(auto it=poses.begin()+1;it!=poses.end();++it)if(it->contains("ranking")) {
        const auto& rank=it->at("ranking");
        const double delta=rank.value("spray_distance_delta_m",rank.at("tcp_delta_m").get<double>());
        range.low=std::min(range.low,delta);range.high=std::max(range.high,delta);
    }
    for(auto it=poses.begin()+1;it!=poses.end();++it)if(it->contains("ranking")) {
        auto& jsonRank=it->at("ranking");
        CollisionPoseRank rank;
        rank.valid=rank.qualified=true;
        rank.direct=jsonRank.value("policy",std::string())==directPoseSelectionPolicy;
        rank.clearance=jsonRank.at("clearance_m");
        rank.orientationDelta=jsonRank.at("orientation_delta_rad");
        rank.tcpDelta=jsonRank.at("tcp_delta_m");
        if(jsonRank.contains("spray_distance_delta_m"))rank.sprayDelta=jsonRank.at("spray_distance_delta_m").get<double>();
        rank.clearanceReward=jsonRank.at("clearance_reward");
        rank.orientationCost=jsonRank.at("orientation_cost");
        scoreQualifiedPose(rank,range);
        if(rank.sprayDelta && !rank.direct)jsonRank["spray_distance_cost"]=*rank.sprayDelta/sprayChangeScale;
        jsonRank["tcp_cost"]=rank.tcpCost;jsonRank["score"]=rank.score;
    }
    std::stable_sort(poses.begin()+1,poses.end(),[](const auto& a,const auto& b){
        const bool rankedA=a.contains("ranking"),rankedB=b.contains("ranking");
        if(!rankedA || !rankedB)return rankedA && !rankedB;
        const auto& x=a.at("ranking");const auto& y=b.at("ranking");
        if(x.at("score")!=y.at("score"))return x.at("score").template get<double>()>y.at("score").template get<double>();
        if(x.contains("spray_distance_delta_m") && y.contains("spray_distance_delta_m") && x.at("spray_distance_delta_m")!=y.at("spray_distance_delta_m"))return x.at("spray_distance_delta_m")<y.at("spray_distance_delta_m");
        if(x.at("tcp_delta_m")!=y.at("tcp_delta_m"))return x.at("tcp_delta_m").template get<double>()<y.at("tcp_delta_m").template get<double>();
        if(x.at("orientation_delta_rad")!=y.at("orientation_delta_rad"))return x.at("orientation_delta_rad").template get<double>()<y.at("orientation_delta_rad").template get<double>();
        return x.at("clearance_m").template get<double>()>y.at("clearance_m").template get<double>();
    });
}
inline void refreshCandidatePoseRanks(PoseJson& poses, double minimum,bool direct=false) {
    if(poses.size()<2)return;
    for(auto it=poses.begin()+1;it!=poses.end();++it) {
        if(!it->contains("ranking"))continue;
        auto& ranking=it->at("ranking");
        auto& p=it->at("point");
        std::optional<double> delta;
        if(p.contains("spray")) {
            auto& spray=p["spray"];
            const double distance=it->at("configurations").empty()?projectedSprayMm(spray,p):
                candidateSprayMm(it->at("configurations").front(),spray,p);
            spray["distance_mm"]=distance;delta=sprayDeltaM(poses[0]["point"],distance);
        }
        const auto rank=collisionPoseRank(true,ranking.at("clearance_m").get<double>(),minimum,
            ranking.at("tcp_delta_m").get<double>(),ranking.at("orientation_delta_rad").get<double>(),delta,direct);
        if(!rank.valid)throw std::runtime_error("Invalid clearance or deviation in saved candidate rank");
        ranking=rank.json();
    }
    sortRankedCandidatePoses(poses);
}
inline void retainSafePose(PoseJson& poses, PoseJson p, const PoseJson& c,
    double minimum, int round, const char* source="collision_spherical",bool direct=false) {
    if(poses.empty() || !c.value("valid",false) || !c.value("ik_valid",false) ||
        !c.contains("q_rad") || !c["q_rad"].is_array() || c["q_rad"].size()!=6 ||
        !c.contains("min_distance_m") || !c["min_distance_m"].is_number())return;
    const double gap=c["min_distance_m"].get<double>();
    if(!std::isfinite(gap) || gap<0 || (minimum>0 && gap<=minimum))return;
    p["cnt"]=optimizationCnt(poses[0]["point"]);
    if(poses[0]["point"].contains("time_s"))p["time_s"]=poses[0]["point"]["time_s"];
    const auto& ref=poses[0]["point"];
    std::optional<double> delta;
    if(p.contains("spray")){
        const double distance=candidateSprayMm(c,p["spray"],p);
        p["spray"]["distance_mm"]=distance;delta=sprayDeltaM(ref,distance);
    }
    const auto rank=collisionPoseRank(true,gap,minimum,(poolPosition(p)-poolPosition(ref)).norm(),poolRotation(p).angularDistance(poolRotation(ref)),delta,direct);
    if(!rank.valid)return;
    const auto sort=[&]() {
        sortRankedCandidatePoses(poses);
        while(poses.size()>maximumSafeOptimizationPoses+1)poses.erase(poses.end()-1);
    };
    for(std::size_t i=0;i<poses.size();++i) {
        auto& entry=poses[i];
        if((poolPosition(entry["point"])-poolPosition(p)).norm()>=1e-7 ||
            poolRotation(entry["point"]).angularDistance(poolRotation(p))>=1e-7)continue;
        if(std::none_of(entry["configurations"].begin(),entry["configurations"].end(),[&](const auto& old){return old.at("q_rad")==c.at("q_rad");}))entry["configurations"].push_back(c);
        entry["state"]="safe";
        if(i && (!entry.contains("ranking") || gap>entry["ranking"]["clearance_m"].template get<double>())) {
            entry["ranking"]=rank.json();sort();
        }
        return;
    }
    poses.push_back({{"original",false},{"point",p},{"state","safe"},
        {"configurations",PoseJson::array({c})},{"source",source},{"search_round",round},{"ranking",rank.json()}});
    sort();
}
}

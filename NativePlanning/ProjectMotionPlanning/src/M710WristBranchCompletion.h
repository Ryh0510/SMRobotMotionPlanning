#pragma once
#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <algorithm>
#include <cmath>

namespace rws_native_planning::detail {
struct WristBranchCompletion {
    std::size_t added=0, affectedLayers=0, limitRejected=0, fkRejected=0, truncatedLayers=0;
    bool cancelled=false;
};

// Caller must verify the M710 controller model, coupling and ordered joints.
// These are kinematic proposals only. The ordinary physical/node/edge gates
// must still check every candidate; no target, limit or acceptance is changed.
inline WristBranchCompletion completeM710WristBranches(const StoredMotionPlan& source,
        CartesianMultiIkResult& ik, const CartesianMultiIkOptions& options) {
    constexpr double pi=3.14159265358979323846;
    WristBranchCompletion stats;
    if(!options.model.worldForwardKinematics || options.lower.size()!=6 || options.upper.size()!=6)
        return stats;
    for(auto& layer:ik.layers) {
        if(layer.pointIndex>=source.cartesianControlPoints.points.size())continue;
        const auto& target=source.cartesianControlPoints.points[layer.pointIndex].tcpPose;
        const auto bases=layer.candidates.size();
        const auto before=bases;
        bool capped=false;
        // Close over newly added roots too: a sparse cache may also omit legal
        // windings of the original wrist. Capacity and deduplication bound it.
        for(std::size_t i=0;i<layer.candidates.size() && !capped;++i) {
            const auto base=layer.candidates[i].joints; // Appending can reallocate.
            if(base.size()!=6)continue;
            for(double d4:{-pi,pi})for(double d6:{-pi,pi}) {
                if(capped)break;
                if(options.cancelled && options.cancelled()){stats.cancelled=true;return stats;}
                auto q=base;q[3]+=d4;q[4]=-q[4];q[5]+=d6;
                bool inside=true;
                for(std::size_t j=0;j<6;++j)
                    inside &= std::isfinite(q[j]) && q[j]>=options.lower[j] && q[j]<=options.upper[j];
                if(!inside){++stats.limitRejected;continue;}
                if(std::any_of(layer.candidates.begin(),layer.candidates.end(),[&](const auto& c){
                    if(c.joints.size()!=6)return false;
                    for(std::size_t j=0;j<6;++j)if(std::abs(c.joints[j]-q[j])>options.duplicateTolerance)return false;
                    return true;
                }))continue;
                const auto actual=options.model.worldForwardKinematics(q);
                const double position=(actual.translation()-target.translation()).norm();
                const double orientation=Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()));
                if(!actual.matrix().allFinite() || !std::isfinite(position) || !std::isfinite(orientation) ||
                   position>options.positionTolerance || orientation>options.orientationTolerance){++stats.fkRejected;continue;}
                if(layer.candidates.size()>=options.maxCandidatesPerPoint){capped=true;break;}
                CartesianIkCandidate c;c.joints=std::move(q);c.positionError=position;c.orientationError=orientation;
                c.tcpPoseMatrix=nativeTcpPoseMatrix(actual);c.tcpPoseValid=actual.matrix().allFinite();
                for(double angle:c.joints)c.turns.push_back(int(std::floor((angle+pi)/(2*pi))));
                if(options.classifyConfiguration)c.configuration=options.classifyConfiguration(c.joints);
                layer.candidates.push_back(std::move(c));++stats.added;
            }
        }
        if(capped){layer.truncated=true;++stats.truncatedLayers;}
        if(layer.candidates.size()>before)++stats.affectedLayers;
    }
    return stats;
}
}

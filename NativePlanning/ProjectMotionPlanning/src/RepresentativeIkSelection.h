#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <vector>
#include <string>
#include <functional>

namespace rws_native_planning::detail {
// Verification fixes the TCP pose. Select only among FK-certified, bounded
// roots, before collision queries. Physical failure never selects a new root.
inline bool useSingleCollisionRepresentative(bool independent,bool collisionOnly,bool coverage,bool fixedJoints) {
    return independent && !fixedJoints && (collisionOnly || coverage);
}
template<class Candidates>
void retainCollisionRepresentative(Candidates& candidates,const std::vector<double>& anchor,
    const std::vector<double>& lower,const std::vector<double>& upper,double pTolerance,double rTolerance,
    const std::string& preferred={},const std::function<std::string(const typename Candidates::value_type&)>& configuration={}) {
    const auto valid=[&](const auto& c) {
        if(c.joints.size()!=lower.size() || upper.size()!=lower.size() || !c.tcpPoseValid ||
            !std::isfinite(c.positionError) || !std::isfinite(c.orientationError) ||
            c.positionError<0 || c.orientationError<0 ||
            c.positionError>std::max(.02,pTolerance) || c.orientationError>std::max(.02,rTolerance))return false;
        for(double x:c.tcpPoseMatrix)if(!std::isfinite(x))return false;
        for(std::size_t j=0;j<c.joints.size();++j)
            if(!std::isfinite(c.joints[j]) || c.joints[j]<lower[j]-1e-9 || c.joints[j]>upper[j]+1e-9)return false;
        return true;
    };
    const auto rank=[&](const auto& c) {
        const int precision=c.positionError<=pTolerance && c.orientationError<=rTolerance?0:
            c.positionError<=.002 && c.orientationError<=.002?1:2;
        double distance=0.;
        if(c.joints.size()!=anchor.size())distance=std::numeric_limits<double>::infinity();
        else for(std::size_t j=0;j<anchor.size();++j)distance+=(c.joints[j]-anchor[j])*(c.joints[j]-anchor[j]);
        const auto key=configuration?configuration(c):std::string();
        int branchDistance=0;
        if(!preferred.empty()) {
            branchDistance=key.empty()?100:0;
            if(!key.empty())for(std::size_t i=0;i<std::max(key.size(),preferred.size());++i)
                if(i>=key.size() || i>=preferred.size() || key[i]!=preferred[i])++branchDistance;
        }
        return std::make_tuple(branchDistance,precision,distance,c.joints);
    };
    auto best=candidates.end();
    for(auto i=candidates.begin();i!=candidates.end();++i)if(valid(*i) && (best==candidates.end() || rank(*i)<rank(*best)))best=i;
    if(best==candidates.end()){candidates.clear();return;}
    if(best!=candidates.begin())candidates.front()=std::move(*best);
    candidates.resize(1);
}
}

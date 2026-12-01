#pragma once
#include <algorithm>
#include <cmath>

namespace rws_native_planning::detail {
// Replay the frozen GPU solver's exact/engineering contract using actual FK.
// Collision and joint-limit validation still run on every retained joint root.
template<class Candidates>
void retainDenseIkCandidates(Candidates& candidates, double positionTolerance,
    double orientationTolerance)
{
    const auto exact=[&](const auto& c) {
        return c.positionError<=positionTolerance && c.orientationError<=orientationTolerance;
    };
    candidates.erase(std::remove_if(candidates.begin(),candidates.end(),[&](const auto& c) {
        return !c.tcpPoseValid || !std::isfinite(c.positionError) || !std::isfinite(c.orientationError) ||
            (!exact(c) && (c.positionError>.02 || c.orientationError>.02));
    }),candidates.end());
    if(std::any_of(candidates.begin(),candidates.end(),exact))
        candidates.erase(std::remove_if(candidates.begin(),candidates.end(),[&](const auto& c) {
            return !exact(c);
        }),candidates.end());
    else if(std::any_of(candidates.begin(),candidates.end(),[](const auto& c) {
        return c.positionError<=.002 && c.orientationError<=.002;
    }))
        candidates.erase(std::remove_if(candidates.begin(),candidates.end(),[](const auto& c) {
            return c.positionError>.002 || c.orientationError>.002;
        }),candidates.end());
}
}

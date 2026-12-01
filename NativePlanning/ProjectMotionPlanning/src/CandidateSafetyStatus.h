#pragma once
#include <cmath>
#include <string>

namespace rws_native_planning::detail {
inline bool clearanceOnlyRejection(const std::string& reason, double distance)
{
    return std::isfinite(distance) && distance>=0. &&
        (reason=="clearance_violation" || reason=="virtual_baffle_clearance_violation");
}
// Safety rejection never determines whether the model has a valid IK root.
inline bool collisionSafetyRejection(const std::string& reason, double distance)
{
    return reason=="state_in_collision" || reason=="collision" ||
        reason=="clearance_violation" || reason=="virtual_baffle_clearance_violation" || reason=="virtual_baffle_collision" ||
        (reason=="clearance_unavailable_or_too_small" && std::isfinite(distance) && distance>=0.);
}
}

#pragma once
#include <algorithm>
#include <cmath>
namespace rws_native_planning {
// Caller checks finiteness and the resource cap before casting to an integer.
inline double externalValidationSteps(double delta, double dt, double jointStep, double timeStep) {
    return std::max({2.0, std::ceil(delta/jointStep), std::ceil(dt/timeStep)});
}
}

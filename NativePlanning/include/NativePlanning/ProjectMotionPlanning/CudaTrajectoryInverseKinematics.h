#pragma once
#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>

namespace rws_native_planning {
class ModelChainKinematics;

// Uses the same actual-model CUDA kernel as external trajectory planning.
// Produces numerical roots; callers retain native FK, limits and graph selection.
decltype(CartesianMultiIkOptions::deviceSeedSolver) cudaTrajectorySeedSolver(
    const ModelChainKinematics& chain, const CartesianMultiIkOptions& options);
}

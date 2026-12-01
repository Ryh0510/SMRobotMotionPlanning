#include <NativePlanning/ProjectMotionPlanning/CudaTrajectoryInverseKinematics.h>
#include "CudaSeedSolver.h"

namespace rws_native_planning {
decltype(CartesianMultiIkOptions::deviceSeedSolver) cudaTrajectorySeedSolver(
    const ModelChainKinematics& chain, const CartesianMultiIkOptions& options)
{
    const auto device=chain.deviceDescription();
    const auto lower=options.lower,upper=options.upper;
    const auto stop=options.cancelled;
    const double pos=options.positionTolerance,rot=options.orientationTolerance;
    return [device,lower,upper,pos,rot,stop](const auto& goals,const auto& seeds,int iterations) {
        return detail::CudaSeedSolver::solveMany(device,goals,seeds,lower,upper,iterations,stop,pos,rot);
    };
}
}

#include <NativePlanning/MotionPlanningIk/SprayIkPlanner.h>

#include <NativePlanning/MotionPlanningIk/IkSolver.h>

namespace rws_native_planning::ik
{
    IkResult SprayIkPlanner::solve(const IkRequest& request)
    {
        return IkSolver::solve(request);
    }
}

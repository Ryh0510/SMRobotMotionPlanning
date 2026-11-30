#pragma once

#include <MotionPlanningCore/MotionPlanning.h>

#include <functional>

namespace motion_planning
{
    // Resample imported FANUC controls for simulation. The result is a geometric
    // approximation using the recorded L speeds and FINE/CNT terminations.
    robottrajectory::CartesianTrajectory sampleFanucProgram(
        const StoredMotionPlan& plan, int frameRate, bool blendCnt,
        const std::function<bool()>& cancelled = {});
}

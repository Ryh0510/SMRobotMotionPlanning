#pragma once

#include <NativePlanning/MotionPlanningIk/IkTypes.h>

namespace rws_native_planning::ik
{
    class SprayIkPlanner
    {
    public:
        static IkResult solve(const IkRequest& request);
    };
}

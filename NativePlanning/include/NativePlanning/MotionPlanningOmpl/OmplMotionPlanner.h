#pragma once

#include <NativePlanning/MotionPlanningCore/MotionPlanning.h>

namespace rws_native_planning
{
    class OmplMotionPlanner final : public IJointMotionPlanner
    {
    public:
        MotionPlanningResult plan(
            const JointPlanningProblem& problem,
            IPlanningScene& scene,
            CancellationToken* cancellation = nullptr) const override;
    };
}

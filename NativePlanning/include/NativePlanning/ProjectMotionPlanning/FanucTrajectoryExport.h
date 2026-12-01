#pragma once

#include <NativePlanning/MotionPlanningCore/MotionPlanning.h>
#include <Eigen/Geometry>
#include <functional>
#include <string>

namespace rws_native_planning
{
    struct FanucTrajectoryExportOptions
    {
        std::string programName = "JHA";
        // Independent actual-model snapshot, runtime joint radians -> world TCP meters.
        std::function<Eigen::Isometry3d(const std::vector<double>&)> worldTcpForwardKinematics;
        // Actual controller joints -> verified per-point FANUC CONFIG and turns.
        // Required; an unknown model must never silently use a template branch.
        std::function<std::string(const std::vector<double>&)> controllerConfiguration;
        bool mapIrb4600StoredJointSigns = false;
    };

    struct FanucTrajectoryExportResult
    {
        bool success = false;
        std::size_t pointCount = 0;
        std::string program;
        std::string error;
    };

    class ProjectFanucTrajectoryExporter
    {
    public:
        // JHA.LS Cartesian targets: joint entry at 10%, then linear at 400 mm/sec, all CNT100.
        // CONFIG is supplied from the selected controller joints, never a template.
        // World coordinates are assigned to UF2; configure that frame and UT1 to
        // match the simulation. No controller calibration or joint-branch conversion.
        static FanucTrajectoryExportResult generate(
            const StoredMotionPlan& plan, const FanucTrajectoryExportOptions& options);
    };
}

#pragma once
#include <NativePlanning/ProjectMotionPlanning/TrajectoryTurnPlanning.h>

#include <NativePlanning/MotionPlanningCore/MotionPlanning.h>

#include <Eigen/Geometry>

#include <cstddef>
#include <array>
#include <limits>
#include <algorithm>
#include <functional>
#include <filesystem>
#include <string>
#include <vector>

namespace simulation_project
{
    struct ProjectDocument;
}

namespace rws_native_planning
{
    enum class CartesianIkToolMode
    {
        Flange,
        FixedTool
    };

    struct CartesianIkOptions
    {
        std::string robotId;
        std::vector<std::string> jointNames;
        std::vector<double> seedJoints;
        CartesianIkToolMode toolMode = CartesianIkToolMode::FixedTool;
        bool usePreviousSolutionAsSeed = true;
        int maxIterations = 1000;
        double tolerance = 1.0e-6;
        double stepSize = 0.1;
        double damping = 0.01;
        // Optional actual-model FK in world coordinates, consuming the stored IK joint
        // convention. Includes the chosen TCP/flange transform; toolMode is then ignored.
        // Without it, the legacy nominal IRB4600 DH model remains available.
        std::function<Eigen::Isometry3d(const std::vector<double>&)> worldForwardKinematics;
        // Optional world geometric Jacobian at the same q/current TCP. False uses
        // finite differences. Callback must not change the FK model or convention.
        std::function<bool(const std::vector<double>&, const Eigen::Isometry3d&,
            Eigen::Matrix<double, 6, 6>&)> worldGeometricJacobian;
    };

    struct CartesianIkPointResult
    {
        std::size_t pointIndex = 0;
        bool success = false;
        std::vector<double> joints;
        double errorNorm = 0.0;
        std::string message;
    };

    struct CartesianIkResult
    {
        bool success = false;
        StoredMotionPlan plan;
        std::vector<CartesianIkPointResult> points;
        std::vector<MotionPlanningDiagnostic> diagnostics;

        std::size_t solvedPointCount() const;
    };

    // Geometric branch signs, independent of candidate order and joint turns.
    // Zero denotes a branch boundary; unavailable models remain unclassified.
    struct CartesianIkConfiguration
    {
        bool available = false;
        int shoulder = 0;
        int elbow = 0;
        int wrist = 0;
        int stableId() const;
    };

    using CartesianIkClassifier = std::function<CartesianIkConfiguration(const std::vector<double>&)>;

    // All angles are in the stored IK convention, in radians. Bounds are finite
    // search windows intersected with known model limits; turn values are retained.
    struct CartesianIkLayer;
    struct CartesianIkCandidate;

    struct CartesianMultiIkOptions
    {
        CartesianIkOptions model;
        // Validated, private FK/Jacobian snapshots. Acceptance and turn/chain
        // decisions remain on the caller; at most six seed solves run concurrently.
        std::vector<CartesianIkOptions> parallelModels;
        // Numerical roots only, one output row per seed. Original FK, winding,
        // configuration, ordered acceptance and physical gates remain native.
        std::function<std::vector<std::vector<double>>(const std::vector<Eigen::Matrix4d>&,
            const std::vector<std::vector<double>>&,int)> deviceSeedSolver;
        std::vector<double> lower;
        std::vector<double> upper;
        int seedCount = 64;
        int seedOffset = 0;
        int maxIterations = 160;
        std::size_t maxCandidatesPerPoint = 512;
        double positionTolerance = 1.0e-6;
        double orientationTolerance = 1.0e-6;
        double duplicateTolerance = 1.0e-4;
        std::function<bool()> cancelled;
        std::function<void(std::size_t, std::size_t)> progress;
        CartesianIkClassifier classifyConfiguration;
        std::function<void(const CartesianIkLayer&)> layerReady;
        // Kinematic hints only: every reused root is checked against actual FK/bounds.
        std::vector<std::vector<std::vector<double>>> cachedCandidates;
        std::vector<std::vector<std::vector<double>>> devicePoseCandidates;
        // Independent proposal batches only: no numerical search for missing/rejected cache.
        bool cachedCandidatesOnly = false;
        // Prior provisional chain: local continuation first, full search on failure.
        std::vector<std::vector<double>> preferredJoints;
        bool planWholeTrajectoryTurns = false;
        std::vector<std::size_t> turnSegmentStarts;
        std::function<void(std::size_t,std::size_t)> turnPlanningProgress;
        // Targeted expansion retains cached roots and searches beyond local continuation.
        std::vector<std::size_t> branchExpansionPoints;
        // Expand every layer even when local continuation succeeds (visual program playback).
        bool expandEveryPoint = false;
        std::vector<std::vector<std::vector<double>>> neighbourSeeds;
        // Optional original-point search only. Called after actual FK/bounds checks;
        // true stops this layer and seeds the next from this accepted unwrapped q.
        // Rejected candidates remain diagnostic data, never accepted-path evidence.
        std::function<bool(std::size_t, const CartesianIkCandidate&)> acceptCandidate;
    };

    struct CartesianIkCandidate
    {
        std::vector<double> joints;
        std::vector<int> turns;
        double positionError = 0.0;
        double orientationError = 0.0;
        CartesianIkConfiguration configuration;
        // Actual model TCP FK for these stored controller joints.  This is
        // serialized as native_fk_tcp_pose and is the only pose allowed to
        // replace an optimized trajectory point.  Keep this as plain doubles
        // so candidate vectors retain their existing MSVC alignment contract.
        std::array<double,16> tcpPoseMatrix{};
        bool tcpPoseValid = false;
        double sampledSprayDistanceM = std::numeric_limits<double>::quiet_NaN();
    };

    inline std::array<double,16> nativeTcpPoseMatrix(const Eigen::Isometry3d& pose)
    {
        std::array<double,16> value{};
        std::copy(pose.matrix().data(),pose.matrix().data()+16,value.begin());
        return value;
    }

    struct CartesianIkLayer
    {
        std::size_t pointIndex = 0;
        double time = 0.0;
        std::vector<CartesianIkCandidate> candidates;
        bool truncated = false;
        std::size_t seedAttempts = 0;
        std::string message;
    };

    struct CartesianMultiIkResult
    {
        bool success = false;
        bool cancelled = false;
        StoredMotionPlan source;
        std::vector<CartesianIkLayer> layers;
        TrajectoryTurnPlan turnPlan;
        std::string message;
    };

    class ProjectTrajectoryInverseKinematics
    {
    public:
        // Private actual-model FK snapshot, no tool/base or nominal-DH assumptions.
        // The callback consumes stored IK angles; not safe for concurrent invocation.
        // Caller opts in only for the ABB4600 six-axis serial arm family.
        static CartesianIkClassifier createIrb4600ConfigurationClassifier(
            const simulation_project::ProjectDocument& document,
            const std::filesystem::path& basePath, const std::string& robotId,
            const std::vector<std::string>& names, bool mapStoredJointSigns,
            std::string& error);

        // Numerical multi-start enumeration, not a proof of exhaustive analytic IK.
        static CartesianMultiIkResult solveAllCartesianControlPoints(
            const StoredMotionPlan& plan, const CartesianMultiIkOptions& options);

        // Read actual model limits without requiring collision configuration.
        // Continuous axes return infinite limits; callers must provide a finite window.
        static bool readRevoluteJointLimits(
            const simulation_project::ProjectDocument& document,
            const std::filesystem::path& basePath, const std::string& robotId,
            const std::vector<std::string>& names, std::vector<double>& lower,
            std::vector<double>& upper, std::string& error);

        static bool selectMultiIkTrajectory(const CartesianMultiIkResult& result,
            const std::vector<std::size_t>& selections, StoredMotionPlan& plan,
            std::string& error);

        static std::vector<std::string> defaultIrb4600JointNames();
        static std::vector<double> irb4600RobotSystemJointValues(
            const std::vector<double>& ikJointValues);

        static CartesianIkResult solveCartesianControlPoints(
            const simulation_project::ProjectDocument& document,
            const StoredMotionPlan& plan,
            const CartesianIkOptions& options);

        static bool applyJointValuesToRobotInitialJoints(
            simulation_project::ProjectDocument& document,
            const std::string& robotId,
            const std::vector<std::string>& jointNames,
            const std::vector<double>& jointValues,
            std::string* errorMessage = nullptr);
    };
}

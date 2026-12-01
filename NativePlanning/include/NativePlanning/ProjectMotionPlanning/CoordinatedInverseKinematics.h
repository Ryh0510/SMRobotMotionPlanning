#pragma once

#include <NativePlanning/MotionPlanningCore/MotionPlanning.h>
#include <Eigen/Geometry>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace robotinstance { class RobotInstance; }
namespace simulation_project { struct ProjectDocument; }

namespace rws_native_planning {

enum class CoordinatedTargetFrame { Workpiece, World, WorldAtReference };
enum class ExternalAxisPolicy { Free, Fixed, Prescribed };
enum class CoordinatedOrientationPolicy { Exact, PositionPriority };

struct CoordinatedFrames {
    Eigen::Isometry3d worldTcp = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d worldWorkpiece = Eigen::Isometry3d::Identity();
};

// Model coordinates, metres and radians throughout. No legacy ABB sign mapping.
// The names are ordered by the TCP chain, then the independent workpiece chain.
// Fingers and other branches never enter the task just because they are movable.
struct CoordinatedIkModel {
    std::string robotId, tcpLink, workpieceLink;
    std::vector<std::string> jointNames;
    std::size_t armJointCount = 0;
    std::vector<double> seed;
    std::vector<JointBound> bounds;
    std::function<CoordinatedFrames(const std::vector<double>&)> forward;
    // Optional native CUDA batch. Accepted states are always checked with forward.
    std::function<std::vector<CoordinatedFrames>(const std::vector<std::vector<double>>&)> deviceForward;
};

class ProjectCoordinatedKinematics {
public:
    // Owns a private model/state snapshot; safe to use on one background worker.
    // Empty link names recognize the explicit Panda/turntable semantic links only.
    // Other models require an explicit binding; no guessing from DOF count.
    static CoordinatedIkModel create(const simulation_project::ProjectDocument&,
        const std::filesystem::path& basePath, const std::string& robotId,
        const std::string& tcpLink, const std::string& workpieceLink, std::string& error);
    static CoordinatedIkModel snapshot(const robotinstance::RobotInstance&,
        const std::string& robotId, const std::string& tcpLink,
        const std::string& workpieceLink);
};

struct CoordinatedIkOptions {
    CoordinatedTargetFrame targetFrame = CoordinatedTargetFrame::Workpiece;
    ExternalAxisPolicy externalPolicy = ExternalAxisPolicy::Free;
    // PositionPriority keeps Cartesian position hard and minimizes orientation
    // deviation locally under joint limits; it does not certify a global minimum.
    CoordinatedOrientationPolicy orientationPolicy = CoordinatedOrientationPolicy::Exact;
    bool useGpu = false;
    // One row per original Cartesian point, columns in external-axis order.
    // Fixed uses the seed angle; Prescribed interpolates these unwrapped values.
    std::vector<std::vector<double>> externalPositions;
    int maxIterations = 250;
    std::size_t maxSamples = 100000;
    double positionTolerance = 5e-5;       // m
    double orientationTolerance = 5e-4;   // rad
    double maxTranslationStep = 0.003;    // m
    double maxRotationStep = 0.02;        // rad
    double maxJointStep = 0.10;           // rad / m, per generated sample
    double trustRegion = 0.08;
    double orientationLength = 0.3;       // converts angular error to a length
    double regularization = 1e-7;
    double externalMotionWeight = 2.0;
    // Conservative, explicitly reported preview defaults if the URDF omits these.
    double fallbackVelocity = 0.5;
    double fallbackAcceleration = 0.5;
    std::function<bool()> cancelled;
    std::function<void(std::size_t, std::size_t)> progress;
    // Optional actual scene checks. Rejection aborts; this is not an obstacle planner.
    std::function<StateValidationResult(const std::vector<double>&)> validateState;
    std::function<StateValidationResult(const std::vector<double>&, const std::vector<double>&)> validateMotion;
};

struct CoordinatedIkResult {
    bool success = false, cancelled = false, collisionChecked = false;
    bool orientationAdjusted = false;
    std::size_t gpuBatches = 0;
    std::string kinematicsBackend = "cpu";
    StoredMotionPlan plan;
    std::vector<MotionPlanningDiagnostic> diagnostics;
    std::string message;
    std::size_t failedSourcePoint = 0;
    double maxPositionError = 0, maxOrientationError = 0;
    double timeScale = 1;
};

// Independent, bounded sequential-QP trajectory solver. No calls to legacy IK,
// nominal DH models, branch enumeration or angle normalization. Optional CUDA
// FK batches accelerate numerical Jacobians; QP and acceptance checks stay native.
class CoordinatedTrajectoryInverseKinematics {
public:
    static CoordinatedIkResult solve(const StoredMotionPlan&, const CoordinatedIkModel&,
        const CoordinatedIkOptions& = {});
};
}

#pragma once
#include <map>

#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <NativePlanning/ProjectMotionPlanning/LayeredIkGraph.h>
#include <SimulationProject/ProjectDocument.h>
#include <optional>
#include <memory>
#include <map>
#include <mutex>

namespace rws_native_planning
{
    struct CandidateValidationCache
    {
        struct Entry { double distance; double penetration; };
        std::mutex mutex;
        // Native-owned geometry pool, separate from candidate pass certificates.
        std::mutex sceneMutex;
        std::shared_ptr<void> sceneResources;
        std::string sceneContext;
        std::string context;
        std::map<std::string,Entry> passed;
        // Native-owned IK proposals.  These are keyed by an immutable pose/
        // model context, so compact Python requests do not have to shuttle
        // roots and warm-start neighbours back and forth on every round.
        struct IkEntry {
            std::vector<std::vector<double>> roots;
            std::vector<double> preferred;
            std::vector<std::vector<double>> neighbours;
        };
        std::map<std::string,IkEntry> ik;
    };
    enum class ExternalTrajectoryFrame { World, Workpiece };

    // Deterministic planning boundary for external callers. No GUI state is mutated.
    // All translations/mesh scales use metres, all joints use runtime-model radians.
    struct ExternalTrajectoryEvaluationRequest
    {
        bool nativeGpuIk=false;
        // Fresh cross-pose CUDA batch, retaining alternative configurations.
        // Independent nodes only; never a connectivity certificate.
        bool nativeAllConfigurationsBatch=false;
        // Bounded read-only analytic branch audit; never supplies accepted IK roots.
        bool diagnoseIkBranches=false;
        bool ignoreJointLimits=false;
        std::size_t retainedSafePoseCount=1;
        bool collisionGenetic3600=false;
        std::vector<std::vector<double>> pointSearchNextJoints;
        StoredMotionPlan plan;
        // Native-only capability, never deserialized from a caller's report/JSON.
        std::shared_ptr<CandidateValidationCache> candidateCache;
        std::string candidateCacheContext;
        std::string geometryPoolContext;
        // Independent replay of exact returned joints; never solve a replacement path.
        robottrajectory::JointTrajectory verificationTrajectory;
        // Optional upsert into a private document. sourcePath may point to external STL.
        std::optional<simulation_project::SceneObjectDesc> workpiece;
        std::string workpieceId;
        ExternalTrajectoryFrame frame = ExternalTrajectoryFrame::World;
        std::string tcpLinkName;
        Eigen::Isometry3d linkFromTcp = Eigen::Isometry3d::Identity();
        std::vector<std::string> collisionDetectorIds;
        CartesianMultiIkOptions ik;
        // Exact SDK-rejected configurations for this immutable model/scene context.
        std::vector<std::vector<double>> controllerRejectedJoints;
        std::vector<std::vector<double>> controllerCollisionJoints;
        std::vector<std::vector<std::vector<double>>> controllerRejectedEdges;
        std::string continuityPolicy = "source_time_velocity";
        double maxJointDelta = 0.5;
        double validationJointStep = 0.02;
        double validationTimeStep = 0.05; // Seconds; sampling only, never a velocity constraint.
        // Explicit dense-only authorization; never implies measured surface geometry.
        std::string interiorPathPolicy = "surface_required";
        std::vector<double> maxJointVelocities;
        bool minimumClearanceEnabled = false;
        bool retainClearanceFallback = false;
        std::optional<double> clearanceFallbackFloor;
        bool directPoseScoring = false;
        double minimumClearance = 0.0;
        // Dimensionless Jacobian: linear rows divided by this characteristic length.
        double jacobianLengthScale = 1.0;
        double minimumSingularValue = 1.0e-4;
        double maximumTcpPositionDeviation = 0.001;
        double maximumTcpOrientationDeviation = 0.01;
        std::size_t maxSamplesPerEdge = 10000;
        // Sparse-search probe: immutable controls and exact endpoint joints; L interiors still use IK.
        robottrajectory::JointTrajectory interiorProbeAnchors;
        // Explicit sparse collision search only; never an execution/continuity certificate.
        bool sparseCollisionOnly = false;
        double interiorTranslationStep = 0.006;
        double interiorRotationStep = 0.017453292519943295;
        bool optimizeAvoidance = false;
        std::vector<double> jointWeights;
        bool controlPointsOnly = false;
        // Independent nodes only: no edges, smoothing or whole-path certificate.
        bool independentPointsOnly = false;
        bool turnPlanningCompleteInput = true;
        // Source IDs prevent subset adjacency from masquerading as path adjacency.
        std::vector<std::size_t> pointSearchSourceIndices;
        std::vector<std::vector<double>> pointSearchPreviousJoints;
        int pointSearchAttempts = 0; // Complete batch iterations, not candidates.
        int pointSearchBatchSize = 64;
        int pointSearchOuterRound = 1;
        bool pointSearchRefineFeasible = false;
        std::vector<std::vector<std::vector<double>>> pointSearchInitialSeeds;
        bool transitionPositionUnbounded = false;
        std::vector<double> pointSearchOriginalDistances;
        std::vector<Eigen::Isometry3d> coverageRankingPosesWorld;
        std::vector<int> pointSearchAttemptLimits;
        int pointSearchSequence = 0;
        int pointSearchPopulationStrategy = 1;
        int pointSearchStartStrategy = 1; // 1 GA, 2 DE, 3 CMA-ES; local refinement follows measured improvement.
        double pointSearchSeconds = 3.0;
        double pointSearchMaxAngleDeg = 30.0;
        // Deterministic single-point spray coverage. These replace the legacy
        // fixed 64/128 candidate semantics when enabled by the caller.
        double pointSearchAngleStepDeg = 3.0;
        double pointSearchDistanceStepMm = 3.0;
        double pointSearchRollStepDeg = 0.0; // 0 keeps the source roll only.
        double pointSearchRollHalfRangeDeg = 65.0;
        int pointSearchEvolutionRounds = 8;
        bool singlePointCoverage = false;
        // Search-only bound for trying the next clearance band after a full
        // interval rejects a locally safe candidate; not a safety threshold.
        std::vector<double> pointSearchMaximumClearances;
        bool streamingPointCoverage = false; // Bounded batches, measured clearance, best candidate only.
        // Keep candidate/search state native and return only point summaries
        // across the external JSON boundary.
        bool compactTransport = false;
        // Native interval scan boundary. When enabled, the evaluator owns
        // dense sampling and interval aggregation; callers must submit only
        // source controls and must not expand them in Python/UI.
        bool nativeIntervalScan = false;
        // For repaired interval scans, derive each interpolated spray target
        // from its own TCP pose and distance instead of linearly interpolating
        // endpoint targets. The legacy endpoint-defined mode remains default.
        bool deriveInterpolatedSprayTargets = false;
        double intervalSpacing = 0.001;
        struct CntArrival {
            double speedMps = 0.;
            int cnt = 100;
            int acc = 100;
            bool fine = false;
            bool joint = false;
        };
        std::vector<CntArrival> cntReviewArrivals;
        std::vector<std::size_t> intervalTrialStarts;
        int intervalIkSeedCount = 2;
        bool denseIntervalValidation = false; // Internal child: actual-model FK required.
        // Independent collision-interval endpoint coverage experiment. The
        // endpoint list is deduplicated before entering the existing native
        // single-point GPU/BVH path.
        bool collisionEndpointCoverage = false;
        bool collisionEndpointCoverageOnly = false;
        std::vector<std::size_t> collisionEndpointIndices;
        std::vector<std::pair<std::size_t,std::size_t>> collisionEndpointSegments;
        std::filesystem::path collisionEndpointCheckpoint;
        std::size_t collisionEndpointBatchSize = 5000;
        std::vector<double> pointSearchMinDistances;
        std::vector<double> pointSearchMaxDistances;
        // Rotation from the submitted target to its immutable original reference.
        std::vector<Eigen::Quaterniond> pointSearchReferenceDelta;
        // Fixed surface spray targets in request frame, metres at native boundary.
        std::vector<Eigen::Vector3d> sprayTargets;
        std::vector<double> sprayDistances;
        // Optional per-point flange safety-cone axes. Boundary spray points
        // fall back to the original green-point-to-TCP ray when omitted.
        std::vector<Eigen::Vector3d> flangeSafetyConeAxes;
        double flangeSafetyConeHalfAngleDeg = 10.0;
        // Source semantics: 0 spray, 1 boundary, 2 free non-spraying transition.
        std::vector<int> pointTypes;
        std::vector<std::string> effectiveMotions; // destination motion, resolved at request boundary
        std::vector<Eigen::Vector3d> transitionCenters;
        std::map<std::string, std::vector<std::string>> collisionPairKeys;
        Eigen::Vector3d transitionAxisRanges = Eigen::Vector3d::Constant(-1); // optional source-local box, metres
        std::vector<Eigen::Quaterniond> transitionReferenceRotations;
        double transitionSearchRadius = 0.3; // metres, anchored to source TCP
        double transitionSearchMaxAngleDeg = 90;
        Eigen::Vector3d sprayAxis = Eigen::Vector3d::UnitZ();
        bool returnCandidates = false;
        std::size_t continuousPathCount = 1;
        int optimizationIterations = 3;
        std::size_t optimizationSeedPaths = 3;
        std::function<void(const std::string&)> progress;
        std::function<bool()> cancelled;
        // Optional main branch for independent point seed selection, never a path certificate.
        std::string requiredFanucConfiguration;
        // Soft collision-only preference; never filters out alternate branches.
        std::string collisionPreferredConfiguration;
        std::vector<double> collisionConfigurationReferenceJoints;
        std::vector<double> maxJointDeltas; // explicit per-axis request; empty retains legacy scalar
    };

    struct ExternalTrajectoryEvaluationResult
    {
        // Set by the evaluator; zero means no dense sampling policy was applied.
        double validationTimeStep = 0.0;
        std::string interiorPathPolicy;
        bool success = false;
        bool cancelled = false;
        // Search feedback, never a proof that no other pose/IK/path exists.
        bool retryWorkpiecePose = false;
        StoredMotionPlan plan;
        std::vector<MotionPlanningDiagnostic> diagnostics;
        std::vector<std::size_t> candidateCounts;
        // Number of collision-free candidates observed across the complete
        // point-search/validation stream. Unlike candidateCounts and
        // candidateLayers this is not reduced to one representative root.
        std::vector<std::size_t> safeCandidateCounts;
        // Per-point histograms for all collision-free search candidates.
        // Bins are theta: 0..80 deg (1 deg), phi: 0..359 deg (3 deg),
        // distance: 5 mm layers, roll: -65..65 deg (3 deg layers).
        std::vector<std::vector<std::size_t>> safeThetaHistogram;
        std::vector<std::vector<std::size_t>> safePhiHistogram;
        std::vector<std::vector<std::size_t>> safeDistanceHistogram;
        // Collision-detector clearance histogram, in 0.5 mm bins from
        // 0 through 20 mm. This is the safety distance used for selection.
        std::vector<std::vector<std::size_t>> safeClearanceHistogram;
        std::vector<std::vector<std::size_t>> safeRollHistogram;
        std::size_t rejectedStates = 0;
        std::size_t rejectedEdges = 0;
        std::vector<CartesianIkLayer> candidateLayers;
        // FK/residual/joint-limit validity, independent of safety rejection.
        std::vector<std::vector<bool>> candidateIkValid;
        std::vector<std::vector<std::string>> candidateRejections;
        std::vector<std::vector<double>> candidateDistances;
        std::vector<LayeredIkPath> continuousPaths;
        // FK snapshots for result.plan.trajectory, including dense/interior
        // samples that are not present in candidateLayers.
        std::vector<Eigen::Isometry3d> jointPointTcpPoses;
        std::vector<std::string> pointSearchReports;
        std::vector<std::string> interiorProbeReports;
        // Compact native interval-scan result.  The bridge serializes this
        // directly and never exposes the dense candidate matrix.
        std::string nativeIntervalScanJson;
        TrajectoryTurnPlan turnPlan;
    };

    class ProjectExternalTrajectoryEvaluator
    {
    public:
        // Synchronous, potentially expensive. Run on a worker, not the GUI thread.
        // Validates joint-linear interpolation against Cartesian-linear/slerp targets.
        // Collision checks are sampled, not a continuous collision certificate.
        static ExternalTrajectoryEvaluationResult evaluate(
            const simulation_project::ProjectDocument& document,
            const std::filesystem::path& projectBasePath,
            const ExternalTrajectoryEvaluationRequest& request);
    };
}

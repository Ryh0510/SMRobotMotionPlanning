#pragma once

#include <Collision/CollisionMotionQuery.h>

namespace simulation_runtime { class ProjectCollisionRuntime; }

namespace rws_native_planning {

// Frozen, detector-scoped geometry only. This does not certify missing robot
// geometry or turn a joint-linear path into a Cartesian L-motion certificate.
collision::CollisionStatus makeDetectorMotionSnapshot(
    const simulation_runtime::ProjectCollisionRuntime& runtime,
    const std::string& detectorId, collision::CollisionMotionSnapshot& output,
    std::string& error);

// AABB separation first, then backend geometry distance when boxes overlap.
// The evaluator and each ANY-point speed bound have exactly the same contract
// as CollisionMotionQuery::path. Geometry/snapshot must remain immutable.
// Clear covers the whole interval under those bounds and numericalTolerance;
// budget/cancellation/missing coverage never become Clear. No first-TOI claim.
collision::MotionQueryResult queryConservativeGeometryPath(
    const collision::CollisionMotionSnapshot& snapshot,
    const collision::CollisionPathEvaluator& evaluate,
    const std::vector<double>& pointSpeedBounds,
    const collision::MotionQueryRequest& request = {});

}

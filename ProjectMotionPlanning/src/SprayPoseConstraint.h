#pragma once
#include <ProjectMotionPlanning/SprayAxisContinuity.h>

namespace motion_planning { namespace detail {
// distance is the original positive first-hit range, or NaN for a transfer.
// The caller independently rechecks first-hit visibility and actual-model FK.
bool constrainedSprayPose(const Eigen::Isometry3d& reference, const Eigen::Vector3d& axis,
    double distance, const Eigen::Vector3d& angles, double distanceShift,
    const SprayAxisContinuityOptions& options, Eigen::Isometry3d& result);
// Conservative deviation from the line between offset endpoint anchors for
// linear TCP translation and shortest-arc quaternion interpolation.
double offsetContourChordBound(const Eigen::Matrix3d& first, const Eigen::Matrix3d& last,
    const Eigen::Vector3d& axis, double signedOffset);
Eigen::Vector3d sprayPoseAngles(const Eigen::Matrix3d& relative, const Eigen::Vector3d& axis);
const char* sprayPoseConstraintName(SprayPoseConstraint constraint);
} }

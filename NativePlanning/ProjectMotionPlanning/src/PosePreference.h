#pragma once
#include <Eigen/Geometry>
#include <tuple>

namespace rws_native_planning {
inline auto posePreference(const Eigen::Vector3d& referencePosition,
    const Eigen::Quaterniond& referenceRotation, double referenceDistance,
    const Eigen::Vector3d& position, const Eigen::Quaterniond& rotation, double distance)
{
    return std::make_tuple((position-referencePosition).norm(),
        std::abs(distance-referenceDistance), referenceRotation.angularDistance(rotation));
}
}

#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <vector>

namespace rws_native_planning::detail
{
    constexpr double zeroSprayDistanceToleranceMeters = 1e-6;

    inline double sphericalSearchDistance(double meters)
    {
        return std::abs(meters) <= zeroSprayDistanceToleranceMeters ? 0.0 : meters;
    }

    inline Eigen::Vector3d sphericalSearchAxis(const Eigen::Matrix3d& sourceRotation,
        const Eigen::Vector3d& localSprayAxis)
    {
        return -(sourceRotation * localSprayAxis).normalized();
    }

    struct SinglePointSeed
    {
        Eigen::Vector3d direction = Eigen::Vector3d::UnitZ();
        double theta = 0.0;
        double phi = 0.0;
        double distance = 0.0;
        double roll = 0.0;
    };

    template<class Emit>
    inline void forEachSinglePointSeed(
        const Eigen::Vector3d& v0,
        const Eigen::Vector3d& e1,
        const Eigen::Vector3d& e2,
        double maxAngleDeg,
        double angleStepDeg,
        double d0,
        double lowerDistance,
        double upperDistance,
        double distanceStepMm,
        double rollStepDeg,
        double rollHalfRangeDeg, Emit&& emit)
    {
        constexpr double pi = 3.1415926535897932384626433832795;
        const double angleStep = std::max(1e-9, angleStepDeg) * pi / 180.0;
        const double maxAngle = std::max(0.0, maxAngleDeg) * pi / 180.0;
        const double distanceStep = std::max(1e-9, distanceStepMm) / 1000.0;
        const double lo = std::min(lowerDistance, upperDistance);
        const double hi = std::max(lowerDistance, upperDistance);

        std::vector<double> distances;
        distances.push_back(std::clamp(d0, lo, hi));
        if(hi > lo + 1e-12) {
            for(double d = lo; d < hi - 1e-12; d += distanceStep)
                distances.push_back(d);
            distances.push_back(hi);
            std::sort(distances.begin(), distances.end());
            distances.erase(std::unique(distances.begin(), distances.end(), [](double a, double b) {
                return std::abs(a-b) <= 1e-10;
            }), distances.end());
        }

        // Roll is sampled around the source roll, within the requested
        // bounded physical window. Coverage must not silently expand to a
        // full 360-degree roll ring.
        std::vector<double> rolls{0.0};
        if(rollStepDeg > 1e-9) {
            rolls.clear();
            const double step = rollStepDeg * pi / 180.0;
            const double half = std::clamp(rollHalfRangeDeg,0.0,180.0) * pi / 180.0;
            for(double roll = -half; roll <= half + 1e-12; roll += step)
                rolls.push_back(roll);
            if(rolls.empty() || rolls.back() < half-1e-12)rolls.push_back(half);
            if(rolls.empty()) rolls.push_back(0.0);
        }

        std::size_t directionCount = 1;
        const int rings = std::max(0, static_cast<int>(std::ceil(maxAngle / angleStep)));
        for(int ring = 1; ring <= rings; ++ring) {
            const double theta = std::min(maxAngle, static_cast<double>(ring) * angleStep);
            const int phiCount = std::max(1, static_cast<int>(std::ceil(2.0*pi*std::sin(theta) / angleStep)));
            directionCount += static_cast<std::size_t>(phiCount);
        }
        const auto append = [&](double theta, double phi) {
            const Eigen::Vector3d direction = (std::cos(theta)*v0 +
                std::sin(theta)*std::cos(phi)*e1 +
                std::sin(theta)*std::sin(phi)*e2).normalized();
            for(double distance : distances)
                for(double roll : rolls)
                    emit(SinglePointSeed{direction,theta,phi,distance,roll});
        };
        append(0.0,0.0);
        for(int ring = 1; ring <= rings; ++ring) {
            const double theta = std::min(maxAngle, static_cast<double>(ring) * angleStep);
            const int phiCount = std::max(1, static_cast<int>(std::ceil(2.0*pi*std::sin(theta) / angleStep)));
            const double phase = (ring % 2) ? pi / static_cast<double>(phiCount) : 0.0;
            for(int m = 0; m < phiCount; ++m)
                append(theta, phase + 2.0*pi*static_cast<double>(m) / static_cast<double>(phiCount));
        }
    }
    inline std::vector<SinglePointSeed> generateSinglePointSeeds(
        const Eigen::Vector3d& v0,const Eigen::Vector3d& e1,const Eigen::Vector3d& e2,
        double maxAngleDeg,double angleStepDeg,double d0,double lowerDistance,double upperDistance,
        double distanceStepMm,double rollStepDeg,double rollHalfRangeDeg=65.0)
    {
        std::vector<SinglePointSeed> seeds;
        forEachSinglePointSeed(v0,e1,e2,maxAngleDeg,angleStepDeg,d0,lowerDistance,upperDistance,
            distanceStepMm,rollStepDeg,rollHalfRangeDeg,[&](const SinglePointSeed& seed){seeds.push_back(seed);});
        return seeds;
    }
}

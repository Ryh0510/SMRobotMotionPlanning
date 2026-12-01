#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>
#include "CntTrajectorySurrogateData.h"

namespace rws_native_planning {

// Empirical WORLD-XYZ geometry for ONE calibrated RoboGuide zigzag path.
// Not a general FANUC CNT algorithm, time law, IK solution or executable path.
// See SMRobotMotionPlanning/CNT_TRAJECTORY_SURROGATE.md for calibration scope.
class CntTrajectorySurrogate final {
public:
    struct Point {
        double progress; // Normalized predicted path arc-progress; NOT seconds.
        std::array<double, 3> worldMm;
    };

    // Inputs: command speed [100,2000] mm/s, CNT [0,100], progress [0,1].
    // Throws std::out_of_range on nonfinite or out-of-calibration inputs.
    static Point evaluate(double speedMmPerSec, double cnt, double progress) {
        validate(speedMmPerSec, cnt, progress);
        const double z = std::log(speedMmPerSec / 447.21359549995793)
                       / 1.4978661367769956;
        const double w = (cnt - 50.0) / 50.0;
        const std::array<double, 10> phi{{1.0, w, z, w*w, z*w, z*z,
                                         w*w*w, z*w*w, z*z*w, z*z*z}};
        using namespace cnt_surrogate_detail;
        // Cubic B-spline, not-a-knot; absolute coefficients include WORLD origin.
        std::size_t span = controlCount - 1;
        if (progress < 1.0) {
            span = 3;
            while (span + 1 < controlCount && progress >= knots[span + 1]) ++span;
        }
        std::array<std::array<double, 3>, 4> d{};
        for (std::size_t j = 0; j < 4; ++j)
            for (std::size_t f = 0; f < phi.size(); ++f)
                for (std::size_t axis = 0; axis < 3; ++axis)
                    d[j][axis] += phi[f] * coefficients[span - 3 + j][f][axis];
        // de Boor evaluation avoids any runtime matrix solver or file loader.
        for (std::size_t r = 1; r <= 3; ++r) {
            for (int j = 3; j >= static_cast<int>(r); --j) {
                const auto i = span - 3 + static_cast<std::size_t>(j);
                const double den = knots[i + 4 - r] - knots[i];
                const double alpha = den > 0.0 ? (progress - knots[i]) / den : 0.0;
                for (std::size_t axis = 0; axis < 3; ++axis)
                    d[j][axis] = (1.0-alpha)*d[j-1][axis] + alpha*d[j][axis];
            }
        }
        return Point{progress, d[3]};
    }

    // Includes both ends. Output is geometry only; no timestamps or joint angles.
    static std::vector<Point> sample(double speedMmPerSec, double cnt,
                                     std::size_t sampleCount = 1001) {
        validate(speedMmPerSec, cnt, 0.0);
        if (sampleCount < 2) throw std::invalid_argument("sampleCount must be >= 2");
        std::vector<Point> points;
        points.reserve(sampleCount);
        for (std::size_t i = 0; i < sampleCount; ++i)
            points.push_back(evaluate(speedMmPerSec, cnt,
                static_cast<double>(i) / static_cast<double>(sampleCount - 1)));
        return points;
    }

private:
    static void validate(double speed, double cnt, double u) {
        if (!std::isfinite(speed) || speed < 100.0 || speed > 2000.0 ||
            !std::isfinite(cnt) || cnt < 0.0 || cnt > 100.0 ||
            !std::isfinite(u) || u < 0.0 || u > 1.0)
            throw std::out_of_range("CNT surrogate requires speed [100,2000] mm/s, CNT [0,100], progress [0,1]");
    }
};
} // namespace rws_native_planning

#include <MotionPlanningCore/CntTrajectorySurrogate.h>
#include <ProjectMotionPlanning/FanucProgramSampling.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <stdexcept>
#include <utility>

namespace motion_planning
{
    namespace
    {
        constexpr double pi = 3.14159265358979323846;
        constexpr std::size_t sampleBudget = 500000;

        struct Move
        {
            Eigen::Isometry3d pose;
            double speed;
            double cnt;
            bool fine;
        };

        void checkCancel(const std::function<bool()> &cancelled)
        {
            if (cancelled && cancelled())
                throw std::runtime_error("Program preparation cancelled");
        }

        Eigen::Isometry3d interpolate(const Eigen::Isometry3d &a, const Eigen::Isometry3d &b, double u)
        {
            Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
            result.translation() = (1 - u) * a.translation() + u * b.translation();
            result.linear() = Eigen::Quaterniond(a.rotation())
                                  .slerp(u, Eigen::Quaterniond(b.rotation()))
                                  .toRotationMatrix();
            return result;
        }

        // Extract a setback scale from the latest FIXED-path empirical function. This is
        // only a local visual approximation on other programs, not a general FANUC model.
        double referenceSetback(double speed, double cnt)
        {
            if (cnt <= 0)
                return 0;
            const double referenceSpeed = std::clamp(speed, 100.0, 2000.0);
            const auto path = motion_planning::CntTrajectorySurrogate::sample(referenceSpeed, cnt, 501);
            const auto baseline = motion_planning::CntTrajectorySurrogate::sample(referenceSpeed, 0, 501);
            const Eigen::Vector3d centre(1394.7999267578125, 1358.1983642578125, 360.7569274902344);
            const std::array<Eigen::Vector3d, 8> controls{{{0, 0, 0},
                                                           {-100, -60, 0},
                                                           {100, -60, 0},
                                                           {-100, 0, 0},
                                                           {100, 0, 0},
                                                           {-100, 60, 0},
                                                           {100, 60, 0},
                                                           {0, 0, 0}}};
            std::vector<double> setbacks;
            for (std::size_t c = 1; c + 1 < controls.size(); ++c)
            {
                const Eigen::Vector3d corner = centre + controls[c];
                double distance = 1e100, zero = 1e100;
                for (std::size_t i = 0; i < path.size(); ++i)
                {
                    distance = std::min(distance, (Eigen::Vector3d(path[i].worldMm.data()) - corner).norm());
                    zero = std::min(zero, (Eigen::Vector3d(baseline[i].worldMm.data()) - corner).norm());
                }
                const auto incoming = (controls[c] - controls[c - 1]).normalized().eval();
                const auto outgoing = (controls[c + 1] - controls[c]).normalized().eval();
                const double turn = (outgoing - incoming).norm();
                if (turn > 1e-6)
                    setbacks.push_back(4 * std::max(0.0, distance - zero) / turn * .001);
            }
            std::sort(setbacks.begin(), setbacks.end());
            return setbacks.empty() ? 0 : setbacks[setbacks.size() / 2];
        }

    } // namespace
    robottrajectory::CartesianTrajectory sampleFanucProgram(const StoredMotionPlan &plan, int frameRate,
                                                            bool blendCnt,
                                                            const std::function<bool()> &cancelled)
    {
        const auto metadata = nlohmann::json::parse(plan.optimizationMetadata, nullptr, false);
        if (!metadata.is_object() || !metadata.contains("fanuc_ls"))
        {
            return plan.cartesianControlPoints;
        }
        const auto &recorded = metadata.at("fanuc_ls").at("moves");
        const auto &controls = plan.cartesianControlPoints.points;
        if (controls.empty() || controls.size() != recorded.size() || (frameRate != 30 && frameRate != 60))
        {
            throw std::runtime_error("Invalid FANUC controls or playback frame rate.");
        }

        std::vector<Move> moves;
        moves.reserve(controls.size());
        for (std::size_t i = 0; i < controls.size(); ++i)
        {
            checkCancel(cancelled);
            const auto &source = recorded.at(i);
            auto termination = source.at("termination").get<std::string>();
            std::transform(termination.begin(), termination.end(), termination.begin(),
                [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });
            const bool fine = termination == "FINE";
            if (!fine && (termination.size() < 4 || termination.compare(0, 3, "CNT") != 0 ||
                !std::all_of(termination.begin() + 3, termination.end(),
                    [](unsigned char ch) { return std::isdigit(ch) != 0; }))) {
                throw std::runtime_error("Invalid FANUC termination.");
            }
            const double cnt = fine ? 0 : std::stod(termination.substr(3));
            const bool entry = i == 0 && source.value("motion", std::string{}) == "J";
            const double speed = entry ? 1.0 : source.at("speed_mm_s").get<double>();
            if (cnt < 0 || cnt > 100 || !std::isfinite(cnt) || speed <= 0 || !std::isfinite(speed) ||
                !controls[i].tcpPose.matrix().allFinite())
            {
                throw std::runtime_error("Invalid FANUC motion data.");
            }
            moves.push_back({controls[i].tcpPose, speed, cnt, fine});
        }

        std::vector<double> trim(moves.size(), 0);
        std::vector<std::pair<std::pair<double, double>, double>> referenceCache;
        for (std::size_t i = 1; i + 1 < moves.size(); ++i)
        {
            checkCancel(cancelled);
            if (!blendCnt)
                continue;
            if (moves[i].fine || moves[i].cnt <= 0)
                continue;
            const auto in = (moves[i].pose.translation() - moves[i - 1].pose.translation()).eval();
            const auto out = (moves[i + 1].pose.translation() - moves[i].pose.translation()).eval();
            if (in.norm() < 1e-8 || out.norm() < 1e-8)
                continue;
            const double turn = (out.normalized() - in.normalized()).norm();
            if (turn < 1e-4 || turn > 1.9999)
                continue;
            const auto key = std::make_pair(moves[i].speed, moves[i].cnt);
            auto cached = std::find_if(referenceCache.begin(), referenceCache.end(),
                                       [&](const auto &v) { return v.first == key; });
            if (cached == referenceCache.end())
            {
                referenceCache.push_back({key, referenceSetback(key.first, key.second)});
                cached = referenceCache.end() - 1;
            }
            trim[i] = std::min({cached->second * turn / std::sqrt(2.0), .45 * in.norm(), .45 * out.norm()});
        }
        auto result = plan.cartesianControlPoints;
        auto &samples = result.points;
        samples.clear();
        samples.push_back(plan.cartesianControlPoints.points.front());
        samples.front().time = 0;
        double time = 0;
        const auto append = [&](const std::function<Eigen::Isometry3d(double)> &evaluate, double speed,
                                bool stopStart, bool stopEnd) {
            // Arc lookup ensures time and orientation advance together on a corner curve.
            std::array<double, 33> length{};
            auto previous = evaluate(0);
            double angle = 0;
            for (int i = 1; i <= 32; ++i)
            {
                const auto current = evaluate(double(i) / 32);
                length[i] = length[i - 1] + (current.translation() - previous.translation()).norm();
                angle += Eigen::Quaterniond(previous.rotation())
                             .angularDistance(Eigen::Quaterniond(current.rotation()));
                previous = current;
            }
            const double extent = length.back();
            if (extent < 1e-10 && angle < 1e-10)
                return;
            const double factor = stopStart && stopEnd ? 1.5 : (stopStart || stopEnd ? 4.0 / 3.0 : 1.0);
            const double duration = std::max(
                {1.0 / frameRate, extent / std::max(1e-6, speed * .001) * factor, angle / (pi / 2) * factor});
            const double countValue = std::max({1.0, std::ceil(duration * frameRate),
                                                std::ceil(extent / .005), std::ceil(angle / (pi / 180))});
            if (countValue > sampleBudget || samples.size() + std::size_t(countValue) > sampleBudget)
                throw std::runtime_error("Program sample budget exceeded");
            const auto count = std::size_t(countValue);
            for (std::size_t n = 1; n <= count; ++n)
            {
                checkCancel(cancelled);
                const double t = double(n) / count;
                const double f = stopStart && stopEnd ? t * t * (3 - 2 * t)
                                 : stopStart          ? t * t * (2 - t)
                                 : stopEnd            ? t + t * t - t * t * t
                                                      : t;
                double u = f;
                if (extent > 1e-10)
                {
                    const auto it = std::lower_bound(length.begin() + 1, length.end(), f * extent);
                    const auto k = std::min<std::size_t>(31, std::size_t(it - length.begin() - 1));
                    u = (k + (f * extent - length[k]) / std::max(1e-15, length[k + 1] - length[k])) / 32;
                }
                robottrajectory::TimedCartesianPoint point;
                point.time = time + t * duration;
                point.tcpPose = evaluate(std::clamp(u, 0.0, 1.0));
                point.linearSpeed = speed * .001;
                samples.push_back(point);
            }
            time += duration;
        };
        for (std::size_t i = 1; i < moves.size(); ++i)
        {
            checkCancel(cancelled);
            const double distance = (moves[i].pose.translation() - moves[i - 1].pose.translation()).norm();
            const auto start = trim[i - 1] > 0 ? interpolate(moves[i - 1].pose, moves[i].pose,
                                                             trim[i - 1] / std::max(distance, 1e-15))
                                               : moves[i - 1].pose;
            const auto end = trim[i] > 0 && distance > 0
                                 ? interpolate(moves[i - 1].pose, moves[i].pose, 1 - trim[i] / distance)
                                 : moves[i].pose;
            const bool stopStart = i == 1 || moves[i - 1].fine;
            const bool stopEnd = trim[i] <= 0 && (moves[i].fine || i + 1 == moves.size());
            append([start, end](double u) { return interpolate(start, end, u); }, moves[i].speed, stopStart,
                   stopEnd);
            if (trim[i] > 0)
            {
                const double after = (moves[i + 1].pose.translation() - moves[i].pose.translation()).norm();
                const auto exit = interpolate(moves[i].pose, moves[i + 1].pose, trim[i] / after);
                const auto corner = moves[i].pose;
                append(
                    [end, corner, exit](double u) {
                        return interpolate(interpolate(end, corner, u), interpolate(corner, exit, u), u);
                    },
                    std::min(moves[i].speed, moves[i + 1].speed), false, false);
            }
        }
        // Duplicate controls may have been collapsed; always retain the final pose.
        if ((samples.back().tcpPose.matrix() - moves.back().pose.matrix()).norm() > 1e-9)
            throw std::runtime_error("Program sampler did not reach its final target");
        return result;
    }
} // namespace motion_planning

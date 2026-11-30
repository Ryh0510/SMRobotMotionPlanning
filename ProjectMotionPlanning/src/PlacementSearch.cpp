#include <ProjectMotionPlanning/PlacementSearch.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>

namespace motion_planning
{
    namespace
    {
        constexpr double pi = 3.14159265358979323846;
        double halton(int n, int base)
        {
            double r = 0, f = 1.0 / base;
            for (; n; n /= base, f /= base)
                r += f * (n % base);
            return r;
        }
        bool stopped(const PlacementSearch::Cancelled &c)
        {
            return c && c();
        }
        bool better(const PlacementCandidate &a, const PlacementCandidate &b)
        {
            const auto key = [](const PlacementCandidate &c) {
                const auto &e = c.evaluation;
                return std::make_tuple(!e.fullPath, -e.coverage, std::floor(e.maxJointStep / .03),
                                       -std::floor(e.minimumLimitMargin / .02),
                                       e.fullPath ? -std::floor(e.minimumJacobianSigma / .01) : 0,
                                       std::floor(c.verticalError / 1e-6), c.referenceDistance);
            };
            return key(a) < key(b);
        }

    } // namespace

    double PlacementSearch::verticalError(const Eigen::Isometry3d &frame, const PlacementSearchOptions &o)
    {
        if (o.verticalAxis < 0)
            return 0;
        double d = frame.linear().col(o.verticalAxis).dot(Eigen::Vector3d::UnitZ());
        if (o.verticalDirection == 1)
            d = -d;
        if (o.verticalDirection == 2)
            d = std::abs(d);
        return std::acos(std::clamp(d, -1.0, 1.0));
    }

    std::vector<Eigen::Isometry3d> PlacementSearch::frames(const PlacementSearchOptions &o)
    {
        if (!o.reference.matrix().allFinite() || !o.minimumOffset.allFinite() ||
            !o.maximumOffset.allFinite() || (o.minimumOffset.array() > o.maximumOffset.array()).any() ||
            o.verticalAxis < -1 || o.verticalAxis > 2 || o.verticalDirection < 0 || o.verticalDirection > 2 ||
            o.candidateBudget < 1 || o.candidateBudget > 2000)
            throw std::runtime_error("Invalid placement search bounds or preference");
        std::vector<Eigen::Matrix3d> rotations;
        if (!o.rotate)
            rotations.push_back(o.reference.linear());
        else
        {
            for (int sign : {1, -1})
            {
                if (o.verticalAxis < 0 && sign < 0)
                    continue;
                if (o.verticalAxis >= 0 && o.verticalDirection != 2 &&
                    sign != (o.verticalDirection == 0 ? 1 : -1))
                    continue;
                Eigen::Matrix3d aligned = o.reference.linear();
                if (o.verticalAxis >= 0)
                    aligned = Eigen::Quaterniond::FromTwoVectors(o.reference.linear().col(o.verticalAxis),
                                                                 sign * Eigen::Vector3d::UnitZ())
                                  .toRotationMatrix() *
                              aligned;
                for (int yaw = 0; yaw < 4; ++yaw)
                    rotations.push_back(
                        Eigen::AngleAxisd(yaw * pi / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                        aligned);
            }
        }
        std::vector<Eigen::Isometry3d> out;
        const auto append = [&](const Eigen::Vector3d &delta, const Eigen::Matrix3d &rotation) {
            Eigen::Isometry3d f = Eigen::Isometry3d::Identity();
            f.linear() = rotation;
            f.translation() = o.reference.translation() + delta;
            if (o.requireVertical && verticalError(f, o) > pi / 180)
                return;
            if ((delta.array() < o.minimumOffset.array() - 1e-10).any() ||
                (delta.array() > o.maximumOffset.array() + 1e-10).any())
                return;
            if (std::none_of(out.begin(), out.end(),
                             [&](const auto &x) { return x.matrix().isApprox(f.matrix(), 1e-8); }))
                out.push_back(f);
        };
        append(Eigen::Vector3d::Zero(), o.reference.linear());
        // Interleave orientations at the same translation instead of exhausting one
        // orientation's spatial samples before considering the opposite axis sign.
        const int positions = std::max(1, o.candidateBudget / int(rotations.size()));
        for (int i = 0; i < positions; ++i)
        {
            Eigen::Vector3d fraction;
            if (i == 0)
                fraction.setConstant(.5);
            else if (i <= 27)
            {
                int k = i - 1;
                for (int j = 0; j < 3; ++j)
                {
                    fraction[j] = double(k % 3) / 2;
                    k /= 3;
                }
            }
            else
                fraction = {halton(i - 26, 2), halton(i - 26, 3), halton(i - 26, 5)};
            const Eigen::Vector3d delta =
                o.minimumOffset + fraction.cwiseProduct(o.maximumOffset - o.minimumOffset);
            for (const auto &r : rotations)
                append(delta, r);
        }
        return out;
    }

    PlacementSearchResult PlacementSearch::run(const PlacementSearchOptions &o, const Evaluator &evaluate,
                                               const Cancelled &cancelled, const Progress &progress)
    {
        PlacementSearchResult result;
        if (!evaluate || o.endpointBudget < 1 || o.fullBudget < 1 || o.resultCount < 1)
            throw std::runtime_error("Invalid placement search budget");
        auto candidates = frames(o);
        std::vector<PlacementCandidate> ranked;
        auto check = [&](PlacementCandidate &c, PlacementCheck stage) {
            if (stopped(cancelled))
                return false;
            c.evaluation = evaluate(c.frame, stage);
            ++result.evaluated;
            return !stopped(cancelled);
        };
        auto coarse = [&](const std::vector<Eigen::Isometry3d> &frames) {
            for (std::size_t i = 0; i < frames.size(); ++i)
            {
                PlacementCandidate c;
                c.frame = frames[i];
                c.verticalError = verticalError(c.frame, o);
                c.referenceDistance = (c.frame.translation() - o.reference.translation()).norm() +
                                      .15 * Eigen::Quaterniond(c.frame.linear())
                                                .angularDistance(Eigen::Quaterniond(o.reference.linear()));
                if (progress)
                    progress("Representative pose search", i, frames.size());
                if (!check(c, PlacementCheck::Representative))
                    return;
                ranked.push_back(std::move(c));
            }
        };
        coarse(candidates);
        if (stopped(cancelled))
        {
            result.cancelled = true;
            return result;
        }
        std::sort(ranked.begin(), ranked.end(), better);
        // Local refinement around the strongest numerical basins, still in the
        // original fixed search box. Reference never changes between attempts.
        std::vector<Eigen::Isometry3d> refinement;
        for (std::size_t i = 0; i < std::min<std::size_t>(6, ranked.size()); ++i)
            for (int j = 0; j < 3; ++j)
                for (int sign : {-1, 1})
                {
                    auto f = ranked[i].frame;
                    f.translation()[j] += sign * (o.maximumOffset[j] - o.minimumOffset[j]) / 8;
                    const Eigen::Vector3d delta = f.translation() - o.reference.translation();
                    if ((delta.array() >= o.minimumOffset.array() - 1e-10).all() &&
                        (delta.array() <= o.maximumOffset.array() + 1e-10).all())
                        refinement.push_back(f);
                }
        coarse(refinement);
        if (stopped(cancelled))
        {
            result.cancelled = true;
            return result;
        }
        if (o.rotate)
        {
            std::vector<Eigen::Isometry3d> yawRefinement;
            for (std::size_t i = 0; i < std::min<std::size_t>(6, ranked.size()); ++i)
                for (int sign : {-1, 1})
                {
                    auto f = ranked[i].frame;
                    f.linear() =
                        Eigen::AngleAxisd(sign * pi / 4, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                        f.linear();
                    if (!o.requireVertical || verticalError(f, o) <= pi / 180)
                        yawRefinement.push_back(f);
                }
            coarse(yawRefinement);
        }
        std::string lastFailure;
        auto finish = [&]() {
            std::sort(ranked.begin(), ranked.end(), better);
            std::vector<PlacementCandidate> controls;
            for (std::size_t i = 0; i < std::min<std::size_t>(o.endpointBudget, ranked.size()); ++i)
            {
                auto c = ranked[i];
                if (c.evaluation.coverage < 1 - 1e-8)
                    continue;
                if (progress)
                    progress("Control point validation", i,
                             std::min<std::size_t>(o.endpointBudget, ranked.size()));
                if (!check(c, PlacementCheck::AllControls))
                    return;
                if (c.evaluation.coverage >= 1 - 1e-8)
                    controls.push_back(std::move(c));
            }
            std::sort(controls.begin(), controls.end(), better);
            for (std::size_t i = 0; i < std::min<std::size_t>(o.fullBudget, controls.size()); ++i)
            {
                auto c = controls[i];
                if (progress)
                    progress("Full path and continuity validation", i,
                             std::min<std::size_t>(o.fullBudget, controls.size()));
                if (!check(c, PlacementCheck::FullPath))
                    return;
                if (c.evaluation.fullPath && c.evaluation.coverage >= 1 - 1e-8 &&
                    c.evaluation.maxJointStep < pi)
                    result.candidates.push_back(std::move(c));
                else if (!c.evaluation.detail.empty())
                    lastFailure = c.evaluation.detail;
            }
        };
        finish();
        // A soft preference is relaxed only when no preferred placement passed the
        // full path. Each tilt is measured against the original requested axis.
        if (result.candidates.empty() && !stopped(cancelled) && !o.requireVertical && o.rotate &&
            o.verticalAxis >= 0)
        {
            std::vector<Eigen::Isometry3d> tilted;
            for (std::size_t i = 0; i < std::min<std::size_t>(8, ranked.size()); ++i)
                for (int axis : {0, 1})
                    for (int sign : {-1, 1})
                    {
                        auto f = ranked[i].frame;
                        f.linear() = Eigen::AngleAxisd(sign * pi / 12, Eigen::Vector3d::Unit(axis))
                                         .toRotationMatrix() *
                                     f.linear();
                        tilted.push_back(f);
                    }
            ranked.clear();
            coarse(tilted);
            finish();
        }
        result.cancelled = stopped(cancelled);
        if (result.cancelled)
        {
            result.candidates.clear();
            result.message = "Placement search cancelled.";
            return result;
        }
        std::sort(result.candidates.begin(), result.candidates.end(), better);
        std::vector<PlacementCandidate> distinct;
        for (const auto &c : result.candidates)
            if (std::none_of(distinct.begin(), distinct.end(), [&](const auto &d) {
                    return c.frame.matrix().isApprox(d.frame.matrix(), 1e-7);
                }))
                distinct.push_back(c);
        if (distinct.size() > std::size_t(o.resultCount))
            distinct.resize(o.resultCount);
        result.candidates = std::move(distinct);
        result.message = result.candidates.empty()
                             ? "No placement passed the full path checks within the search bounds."
                             : "Placement candidates passed full-path IK and continuity checks.";
        if (result.candidates.empty() && !lastFailure.empty())
            result.message += "\nLast full path check: " + lastFailure;
        return result;
    }

} // namespace motion_planning

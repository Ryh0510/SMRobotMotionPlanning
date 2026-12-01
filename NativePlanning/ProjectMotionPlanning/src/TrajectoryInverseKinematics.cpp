#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>

#include <SimulationProject/ProjectDocument.h>
#include <SimulationRuntime/ProjectSimulationRuntime.h>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <memory>
#include <limits>
#include <sstream>
#include <utility>
#include <future>
#include <atomic>

namespace rws_native_planning
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;
        constexpr std::size_t kIrb4600JointCount = 6;

        struct DhParam
        {
            double a = 0.0;
            double alpha = 0.0;
            double d = 0.0;
            double thetaOffset = 0.0;
        };

        std::vector<DhParam> irb4600DhParamsMeters()
        {
            constexpr double mmToMeters = 0.001;
            return {
                { 0.0 * mmToMeters, 0.0, 495.0 * mmToMeters, 0.0 },
                { 175.0 * mmToMeters, -kPi / 2.0, 0.0 * mmToMeters, -kPi / 2.0 },
                { 900.0 * mmToMeters, 0.0, 0.0 * mmToMeters, 0.0 },
                { 175.0 * mmToMeters, -kPi / 2.0, 960.0 * mmToMeters, 0.0 },
                { 0.0 * mmToMeters, kPi / 2.0, 0.0 * mmToMeters, 0.0 },
                { 0.0 * mmToMeters, -kPi / 2.0, 135.0 * mmToMeters, kPi }
            };
        }

        Eigen::Matrix4d fixedToolTransformMeters()
        {
            Eigen::Matrix4d transform;
            transform <<
                -0.4899, 0.0, -0.8718, -0.096651,
                -0.8718, 0.0, 0.4899, 0.054238,
                -0.0000, 1.0, -0.0000, 1.219800,
                0.0000, 0.0, 0.0000, 1.000000;
            return transform;
        }

        double normalizeAngle(double angle)
        {
            if(!std::isfinite(angle)) {
                return 0.0;
            }
            double normalized = std::fmod(angle, 2.0 * kPi);
            if(normalized > kPi) {
                normalized -= 2.0 * kPi;
            } else if(normalized < -kPi) {
                normalized += 2.0 * kPi;
            }
            return normalized;
        }

        Eigen::Matrix4d makeTransform(const simulation_project::TransformDesc& desc)
        {
            Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
            transform.block<3, 1>(0, 3) = Eigen::Vector3d(desc.x, desc.y, desc.z);
            transform.block<3, 3>(0, 0) =
                (Eigen::AngleAxisd(desc.yaw, Eigen::Vector3d::UnitZ()) *
                 Eigen::AngleAxisd(desc.pitch, Eigen::Vector3d::UnitY()) *
                 Eigen::AngleAxisd(desc.roll, Eigen::Vector3d::UnitX()))
                    .toRotationMatrix();
            return transform;
        }

        Eigen::Matrix4d forwardKinematicsModifiedDh(
            const std::vector<DhParam>& dhParams,
            const std::vector<double>& joints)
        {
            Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
            const std::size_t jointCount = std::min(dhParams.size(), joints.size());

            for(std::size_t index = 0; index < jointCount; ++index) {
                const DhParam& dh = dhParams[index];
                const double theta = joints[index] + dh.thetaOffset;
                const double cosTheta = std::cos(theta);
                const double sinTheta = std::sin(theta);
                const double cosAlpha = std::cos(dh.alpha);
                const double sinAlpha = std::sin(dh.alpha);

                Eigen::Matrix4d jointTransform;
                jointTransform <<
                    cosTheta, -sinTheta, 0.0, dh.a,
                    sinTheta * cosAlpha, cosTheta * cosAlpha, -sinAlpha, -sinAlpha * dh.d,
                    sinTheta * sinAlpha, cosTheta * sinAlpha, cosAlpha, cosAlpha * dh.d,
                    0.0, 0.0, 0.0, 1.0;
                transform = transform * jointTransform;
            }

            return transform;
        }

        Eigen::VectorXd poseError(
            const Eigen::Matrix4d& current,
            const Eigen::Matrix4d& desired)
        {
            Eigen::VectorXd error(6);
            error.head<3>() = desired.block<3, 1>(0, 3) - current.block<3, 1>(0, 3);

            const Eigen::Matrix3d currentRotation = current.block<3, 3>(0, 0);
            const Eigen::Matrix3d desiredRotation = desired.block<3, 3>(0, 0);
            const Eigen::Matrix3d rotationError = desiredRotation * currentRotation.transpose();
            const double traceValue = rotationError.trace();
            const double angle = std::acos(std::clamp((traceValue - 1.0) / 2.0, -1.0, 1.0));

            if(angle < 1.0e-10) {
                error.tail<3>() = Eigen::Vector3d::Zero();
            } else {
                Eigen::Vector3d axis;
                axis << rotationError(2, 1) - rotationError(1, 2),
                    rotationError(0, 2) - rotationError(2, 0),
                    rotationError(1, 0) - rotationError(0, 1);
                axis /= 2.0 * std::sin(angle);
                error.tail<3>() = axis * angle;
            }

            return error;
        }

        Eigen::MatrixXd computeJacobianModifiedDh(
            const std::vector<DhParam>& dhParams,
            const std::vector<double>& joints)
        {
            Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(6, static_cast<int>(joints.size()));
            std::vector<Eigen::Matrix4d> transforms(joints.size());
            Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();

            for(std::size_t index = 0; index < joints.size() && index < dhParams.size(); ++index) {
                const DhParam& dh = dhParams[index];
                const double theta = joints[index] + dh.thetaOffset;
                const double cosTheta = std::cos(theta);
                const double sinTheta = std::sin(theta);
                const double cosAlpha = std::cos(dh.alpha);
                const double sinAlpha = std::sin(dh.alpha);

                Eigen::Matrix4d jointTransform;
                jointTransform <<
                    cosTheta, -sinTheta, 0.0, dh.a,
                    sinTheta * cosAlpha, cosTheta * cosAlpha, -sinAlpha, -sinAlpha * dh.d,
                    sinTheta * sinAlpha, cosTheta * sinAlpha, cosAlpha, cosAlpha * dh.d,
                    0.0, 0.0, 0.0, 1.0;
                transform = transform * jointTransform;
                transforms[index] = transform;
            }

            if(transforms.empty()) {
                return jacobian;
            }

            const Eigen::Vector3d pEnd = transforms.back().block<3, 1>(0, 3);

            for(std::size_t column = 0; column < joints.size(); ++column) {
                Eigen::Vector3d zAxis;
                Eigen::Vector3d origin;
                if(column == 0) {
                    zAxis << 0.0, 0.0, 1.0;
                    origin << 0.0, 0.0, 0.0;
                } else {
                    zAxis = transforms[column].block<3, 1>(0, 2);
                    origin = transforms[column].block<3, 1>(0, 3);
                }

                jacobian.block<3, 1>(0, static_cast<int>(column)) = zAxis.cross(pEnd - origin);
                jacobian.block<3, 1>(3, static_cast<int>(column)) = zAxis;
            }
            return jacobian;
        }

        struct IkAttempt
        {
            bool success = false;
            std::vector<double> joints;
            double errorNorm = std::numeric_limits<double>::infinity();
        };

        Eigen::Matrix<double, 6, 1> rigidPoseError(
            const Eigen::Matrix4d& current, const Eigen::Matrix4d& desired)
        {
            Eigen::Matrix<double, 6, 1> error;
            error.head<3>() = desired.block<3, 1>(0, 3) - current.block<3, 1>(0, 3);
            const Eigen::AngleAxisd rotation(desired.block<3, 3>(0, 0) *
                current.block<3, 3>(0, 0).transpose());
            error.tail<3>() = rotation.axis() * rotation.angle();
            return error;
        }

        bool rigidTarget(const Eigen::Matrix4d& input, Eigen::Matrix4d& target)
        {
            if(!input.allFinite() ||
                (input.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1.0e-8) { return false; }
            const Eigen::Matrix3d rotation = input.block<3, 3>(0, 0);
            if(rotation.determinant() <= 0.0 ||
                (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() > 0.05) {
                return false;
            }
            // Imported decimal matrices may not lie exactly on SO(3).
            const Eigen::JacobiSVD<Eigen::Matrix3d> svd(rotation, Eigen::ComputeFullU | Eigen::ComputeFullV);
            target = input;
            target.block<3, 3>(0, 0) = svd.matrixU() * svd.matrixV().transpose();
            return true;
        }

        IkAttempt solveModelPose(const Eigen::Matrix4d& desired,
            const std::vector<double>& seed, const CartesianIkOptions& options,
            const CartesianMultiIkOptions* multi = nullptr)
        {
            // Required callback: diagnose an invalid CPU lane at its boundary.
            if(!options.worldForwardKinematics)
                throw std::runtime_error("CPU IK callback missing: worldForwardKinematics");
            IkAttempt attempt;
            attempt.joints = seed;
            constexpr double probe = 1.0e-6;
            for(int iteration = 0; iteration < options.maxIterations; ++iteration) {
                if(multi && multi->cancelled && multi->cancelled()) { return attempt; }
                const Eigen::Matrix4d current = options.worldForwardKinematics(attempt.joints).matrix();
                if(!current.allFinite()) { return attempt; }
                const auto error = rigidPoseError(current, desired);
                attempt.errorNorm = error.norm();
                if(multi ? (error.head<3>().norm() <= multi->positionTolerance &&
                            error.tail<3>().norm() <= multi->orientationTolerance)
                         : attempt.errorNorm <= options.tolerance) {
                    attempt.success = true; return attempt;
                }
                Eigen::Matrix<double, 6, 6> jacobian;
                const bool geometric=options.worldGeometricJacobian &&
                    options.worldGeometricJacobian(attempt.joints,Eigen::Isometry3d(current),jacobian);
                if(!geometric) for(std::size_t column = 0; column < kIrb4600JointCount; ++column) {
                    auto perturbed = attempt.joints;
                    perturbed[column] += probe;
                    const Eigen::Matrix4d pose = options.worldForwardKinematics(perturbed).matrix();
                    if(!pose.allFinite()) { return attempt; }
                    jacobian.col(static_cast<int>(column)) = rigidPoseError(current, pose) / probe;
                }
                Eigen::Matrix<double,6,6> normal;
                normal.noalias()=jacobian*jacobian.transpose();
                normal.diagonal().array()+=options.damping*options.damping;
                Eigen::Matrix<double, 6, 1> delta = jacobian.transpose() *
                    normal.ldlt().solve(error);
                if(!delta.allFinite()) { return attempt; }
                // Limit joint steps and backtrack near singularities or distant initial seeds.
                delta *= std::min(options.stepSize, 0.35 / std::max(0.35, delta.cwiseAbs().maxCoeff()));
                bool improved = false;
                for(int backtrack = 0; backtrack < 12; ++backtrack) {
                    auto candidate = attempt.joints;
                    for(std::size_t j = 0; j < candidate.size(); ++j) {
                        candidate[j] += delta(static_cast<int>(j));
                        if(!multi) { candidate[j] = normalizeAngle(candidate[j]); }
                    }
                    const Eigen::Matrix4d pose = options.worldForwardKinematics(candidate).matrix();
                    const double norm = pose.allFinite() ? rigidPoseError(pose, desired).norm()
                        : std::numeric_limits<double>::infinity();
                    if(norm < attempt.errorNorm) {
                        attempt.joints = std::move(candidate);
                        attempt.errorNorm = norm;
                        improved = true;
                        break;
                    }
                    delta *= 0.5;
                }
                if(!improved) { break; }
            }
            attempt.success = attempt.errorNorm <= options.tolerance;
            return attempt;
        }

        IkAttempt solveSinglePose(
            const std::vector<DhParam>& dhParams,
            const Eigen::Matrix4d& desired,
            const std::vector<double>& seed,
            const CartesianIkOptions& options)
        {
            IkAttempt attempt;
            attempt.joints = seed;
            if(attempt.joints.size() != dhParams.size()) {
                attempt.joints.assign(dhParams.size(), 0.0);
            }

            const double dampingSquared = options.damping * options.damping;
            for(int iteration = 0; iteration < options.maxIterations; ++iteration) {
                const Eigen::Matrix4d current = forwardKinematicsModifiedDh(dhParams, attempt.joints);
                const Eigen::VectorXd error = poseError(current, desired);
                attempt.errorNorm = error.norm();
                if(attempt.errorNorm <= options.tolerance) {
                    attempt.success = true;
                    return attempt;
                }

                const Eigen::MatrixXd jacobian = computeJacobianModifiedDh(dhParams, attempt.joints);
                const Eigen::MatrixXd regularizer =
                    dampingSquared * Eigen::MatrixXd::Identity(6, 6);
                Eigen::VectorXd delta =
                    options.stepSize *
                    jacobian.transpose() *
                    (jacobian * jacobian.transpose() + regularizer).ldlt().solve(error);

                if(!delta.allFinite()) {
                    break;
                }

                for(int index = 0; index < delta.size(); ++index) {
                    attempt.joints[static_cast<std::size_t>(index)] =
                        normalizeAngle(attempt.joints[static_cast<std::size_t>(index)] + delta(index));
                }
            }

            const Eigen::Matrix4d finalPose = forwardKinematicsModifiedDh(dhParams, attempt.joints);
            attempt.errorNorm = poseError(finalPose, desired).norm();
            attempt.success = attempt.errorNorm <= options.tolerance;
            return attempt;
        }

        std::vector<std::vector<double>> makeSeedSet(
            const std::vector<double>& preferredSeed,
            const std::vector<double>& previousSolution)
        {
            std::vector<std::vector<double>> seeds;
            auto appendSeed = [&](std::vector<double> seed) {
                if(seed.size() != kIrb4600JointCount) {
                    return;
                }
                for(double& joint : seed) {
                    joint = normalizeAngle(joint);
                }
                if(std::find(seeds.begin(), seeds.end(), seed) == seeds.end()) {
                    seeds.push_back(std::move(seed));
                }
            };

            appendSeed(previousSolution);
            appendSeed(preferredSeed);
            appendSeed({ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 });
            appendSeed({ 0.0, -0.4, 0.6, 0.0, 0.4, 0.0 });
            appendSeed({ 0.0, 0.5, -0.6, 0.0, -0.4, 0.0 });
            appendSeed({ kPi / 2.0, -0.4, 0.6, 0.0, 0.4, 0.0 });
            appendSeed({ -kPi / 2.0, -0.4, 0.6, 0.0, 0.4, 0.0 });
            return seeds;
        }

        const simulation_project::RobotDesc* findRobot(
            const simulation_project::ProjectDocument& document,
            const std::string& robotId)
        {
            const auto it = std::find_if(
                document.robots.begin(),
                document.robots.end(),
                [&](const simulation_project::RobotDesc& robot) {
                    return robot.id == robotId;
                });
            return it == document.robots.end() ? nullptr : &(*it);
        }

        std::vector<std::string> resolvedJointNames(
            const StoredMotionPlan& plan,
            const CartesianIkOptions& options)
        {
            if(options.jointNames.size() == kIrb4600JointCount) {
                return options.jointNames;
            }
            if(plan.jointNames.size() == kIrb4600JointCount) {
                return plan.jointNames;
            }
            return ProjectTrajectoryInverseKinematics::defaultIrb4600JointNames();
        }

        MotionPlanningDiagnostic diagnostic(std::string code, std::string message)
        {
            MotionPlanningDiagnostic item;
            item.code = std::move(code);
            item.message = std::move(message);
            return item;
        }
    }

    std::size_t CartesianIkResult::solvedPointCount() const
    {
        return static_cast<std::size_t>(std::count_if(
            points.begin(),
            points.end(),
            [](const CartesianIkPointResult& point) {
                return point.success;
            }));
    }

    std::vector<std::string> ProjectTrajectoryInverseKinematics::defaultIrb4600JointNames()
    {
        return { "Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6" };
    }

    std::vector<double> ProjectTrajectoryInverseKinematics::irb4600RobotSystemJointValues(
        const std::vector<double>& ikJointValues)
    {
        std::vector<double> robotJointValues = ikJointValues;
        if(robotJointValues.size() > 0) {
            robotJointValues[0] = -robotJointValues[0];
        }
        if(robotJointValues.size() > 3) {
            robotJointValues[3] = -robotJointValues[3];
        }
        if(robotJointValues.size() > 4) {
            robotJointValues[4] = -robotJointValues[4];
        }
        if(robotJointValues.size() > 5) {
            robotJointValues[5] = -robotJointValues[5];
        }
        return robotJointValues;
    }

    CartesianIkResult ProjectTrajectoryInverseKinematics::solveCartesianControlPoints(
        const simulation_project::ProjectDocument& document,
        const StoredMotionPlan& plan,
        const CartesianIkOptions& options)
    {
        CartesianIkResult result;
        result.plan = plan;
        result.plan.trajectory.points.clear();
        result.plan.trajectory.name = plan.name.empty() ? plan.id + "_ik" : plan.name + "_ik";
        result.plan.trajectory.interpolation = plan.cartesianControlPoints.interpolation;

        const std::string robotId = !options.robotId.empty() ? options.robotId : plan.robotId;
        if(robotId.empty()) {
            result.diagnostics.push_back(diagnostic("robot_required", "Robot id is required for inverse kinematics."));
            return result;
        }
        if(plan.cartesianControlPoints.empty()) {
            result.diagnostics.push_back(diagnostic(
                "cartesian_points_required",
                "The selected trajectory has no cartesian control points to solve."));
            return result;
        }

        const simulation_project::RobotDesc* robot = findRobot(document, robotId);
        if(robot == nullptr) {
            result.diagnostics.push_back(diagnostic("robot_not_found", "Selected robot is not in the project."));
            return result;
        }

        if(options.maxIterations <= 0 || !std::isfinite(options.tolerance) || options.tolerance <= 0.0 ||
            !std::isfinite(options.stepSize) || options.stepSize <= 0.0 ||
            !std::isfinite(options.damping) || options.damping <= 0.0) {
            result.diagnostics.push_back(diagnostic("invalid_ik_options", "IK parameters must be finite and positive."));
            return result;
        }
        result.plan.robotId = robotId;
        result.plan.jointNames = resolvedJointNames(plan, options);

        const std::vector<DhParam> dhParams = irb4600DhParamsMeters();
        const Eigen::Matrix4d worldFromBase = makeTransform(robot->baseTransform);
        const Eigen::Matrix4d baseFromWorld = worldFromBase.inverse();
        const Eigen::Matrix4d toolTransform = fixedToolTransformMeters();
        std::vector<double> preferredSeed = options.seedJoints;
        if(preferredSeed.size() != kIrb4600JointCount) {
            preferredSeed.assign(kIrb4600JointCount, 0.0);
        }

        std::vector<double> previousSolution;
        result.points.reserve(plan.cartesianControlPoints.points.size());
        result.plan.trajectory.points.reserve(plan.cartesianControlPoints.points.size());

        for(std::size_t pointIndex = 0; pointIndex < plan.cartesianControlPoints.points.size(); ++pointIndex) {
            const robottrajectory::TimedCartesianPoint& cartesianPoint =
                plan.cartesianControlPoints.points[pointIndex];
            const Eigen::Matrix4d baseFromTarget = baseFromWorld * cartesianPoint.tcpPose.matrix();
            const Eigen::Matrix4d flangeTarget = options.toolMode == CartesianIkToolMode::FixedTool
                ? baseFromTarget * toolTransform.inverse()
                : baseFromTarget;

            CartesianIkPointResult pointResult;
            pointResult.pointIndex = pointIndex;

            Eigen::Matrix4d worldTarget;
            if(options.worldForwardKinematics && !rigidTarget(cartesianPoint.tcpPose.matrix(), worldTarget)) {
                pointResult.message = "Invalid cartesian target: expected a finite rigid pose.";
                result.diagnostics.push_back(diagnostic("invalid_ik_pose", pointResult.message));
                result.points.push_back(std::move(pointResult));
                continue;
            }
            IkAttempt bestAttempt;
            const std::vector<std::vector<double>> seeds = makeSeedSet(
                preferredSeed,
                options.usePreviousSolutionAsSeed ? previousSolution : std::vector<double>());
            for(const std::vector<double>& seed : seeds) {
                IkAttempt attempt = options.worldForwardKinematics
                    ? solveModelPose(worldTarget, seed, options)
                    : solveSinglePose(dhParams, flangeTarget, seed, options);
                if(attempt.errorNorm < bestAttempt.errorNorm) {
                    bestAttempt = std::move(attempt);
                }
                if(bestAttempt.success) {
                    break;
                }
            }

            pointResult.success = bestAttempt.success;
            pointResult.joints = bestAttempt.joints;
            pointResult.errorNorm = bestAttempt.errorNorm;
            if(!pointResult.success) {
                std::ostringstream stream;
                stream << "IK failed for control point " << (pointIndex + 1)
                    << " with final error " << pointResult.errorNorm << ".";
                pointResult.message = stream.str();
                result.diagnostics.push_back(diagnostic("ik_point_failed", pointResult.message));
                result.points.push_back(std::move(pointResult));
                continue;
            }

            robottrajectory::TimedJointPoint jointPoint;
            jointPoint.time = cartesianPoint.time;
            jointPoint.q = pointResult.joints;
            result.plan.trajectory.points.push_back(std::move(jointPoint));

            previousSolution = pointResult.joints;
            preferredSeed = pointResult.joints;
            result.points.push_back(std::move(pointResult));
        }

        result.success = result.plan.trajectory.points.size() == plan.cartesianControlPoints.points.size();
        if(!result.success && result.diagnostics.empty()) {
            result.diagnostics.push_back(diagnostic("ik_failed", "Inverse kinematics failed."));
        }
        return result;
    }

    bool ProjectTrajectoryInverseKinematics::applyJointValuesToRobotInitialJoints(
        simulation_project::ProjectDocument& document,
        const std::string& robotId,
        const std::vector<std::string>& jointNames,
        const std::vector<double>& jointValues,
        std::string* errorMessage)
    {
        if(robotId.empty()) {
            if(errorMessage != nullptr) {
                *errorMessage = "Robot id is required.";
            }
            return false;
        }
        if(jointNames.size() != jointValues.size()) {
            if(errorMessage != nullptr) {
                *errorMessage = "Joint names must match joint values.";
            }
            return false;
        }

        auto robotIt = std::find_if(
            document.robots.begin(),
            document.robots.end(),
            [&](const simulation_project::RobotDesc& robot) {
                return robot.id == robotId;
            });
        if(robotIt == document.robots.end()) {
            if(errorMessage != nullptr) {
                *errorMessage = "Selected robot is not in the project.";
            }
            return false;
        }

        robotIt->initialJoints.erase(
            std::remove_if(
                robotIt->initialJoints.begin(),
                robotIt->initialJoints.end(),
                [&](const simulation_project::JointValueDesc& joint) {
                    return std::find(jointNames.begin(), jointNames.end(), joint.jointName) != jointNames.end();
                }),
            robotIt->initialJoints.end());

        for(std::size_t index = 0; index < jointNames.size(); ++index) {
            simulation_project::JointValueDesc joint;
            joint.jointName = jointNames[index];
            joint.value = jointValues[index];
            robotIt->initialJoints.push_back(std::move(joint));
        }
        return true;
    }

    bool ProjectTrajectoryInverseKinematics::readRevoluteJointLimits(
        const simulation_project::ProjectDocument& document,
        const std::filesystem::path& basePath, const std::string& robotId,
        const std::vector<std::string>& names, std::vector<double>& lower,
        std::vector<double>& upper, std::string& error)
    {
        simulation_runtime::ProjectSimulationRuntime runtime;
        const auto loaded = runtime.loadProject(document, basePath);
        if(!loaded.success) { error = loaded.message; return false; }
        const auto* item = runtime.robot(robotId);
        if(!item) { error = "Robot model not available."; return false; }
        lower.clear(); upper.clear();
        for(const auto& name : names) {
            const auto it = std::find_if(item->model.joints.begin(), item->model.joints.end(),
                [&](const robot::RobotJoint& joint) { return joint.name == name; });
            if(it == item->model.joints.end() || it->type != robot::JointType::Revolute ||
                it->isLoop || it->dofIndex < 0) {
                error = "Multi IK requires six independent revolute joints: " + name;
                return false;
            }
            if(!it->continuous && (!it->hasPositionLimits ||
                !std::isfinite(it->lowerPositionLimit) || !std::isfinite(it->upperPositionLimit) ||
                it->lowerPositionLimit > it->upperPositionLimit)) {
                error = "Missing joint position limits: " + name; return false;
            }
            lower.push_back(it->continuous ? -std::numeric_limits<double>::infinity() : it->lowerPositionLimit);
            upper.push_back(it->continuous ? std::numeric_limits<double>::infinity() : it->upperPositionLimit);
        }
        return true;
    }

    int CartesianIkConfiguration::stableId() const
    {
        if(!available || std::abs(shoulder) != 1 || std::abs(elbow) != 1 || std::abs(wrist) != 1) { return 0; }
        return 1 + (shoulder < 0 ? 4 : 0) + (elbow < 0 ? 2 : 0) + (wrist < 0 ? 1 : 0);
    }

    CartesianIkClassifier ProjectTrajectoryInverseKinematics::createIrb4600ConfigurationClassifier(
        const simulation_project::ProjectDocument& document, const std::filesystem::path& basePath,
        const std::string& robotId, const std::vector<std::string>& names, bool mapStoredJointSigns,
        std::string& error)
    {
        if(names.size() != 6) { error = "Configuration classification requires six serial joints."; return {}; }
        auto runtime = std::make_shared<simulation_runtime::ProjectSimulationRuntime>();
        const auto loaded = runtime->loadProject(document, basePath);
        if(!loaded.success) { error = loaded.message; return {}; }
        const auto* item = runtime->robot(robotId);
        if(!item || !item->instance) { error = "Configuration robot snapshot is unavailable."; return {}; }
        std::array<robot::RobotJoint, 6> joints;
        for(std::size_t j = 0; j < joints.size(); ++j) {
            const auto it = std::find_if(item->model.joints.begin(), item->model.joints.end(),
                [&](const auto& joint) { return joint.name == names[j]; });
            if(it == item->model.joints.end() || it->type != robot::JointType::Revolute ||
                it->isLoop || it->dofIndex < 0 || !it->axis_local.allFinite() || it->axis_local.norm() < 1.0e-8 ||
                (j > 0 && it->parent != joints[j - 1].child)) {
                error = "Unsupported shoulder/elbow/wrist joint chain: " + names[j]; return {};
            }
            joints[j] = *it;
        }
        error.clear();
        return [runtime, robotId, joints, mapStoredJointSigns](const std::vector<double>& stored) {
            CartesianIkConfiguration result;
            if(stored.size() != 6 || !std::all_of(stored.begin(), stored.end(),
                [](double q) { return std::isfinite(q); })) { return result; }
            const auto values = mapStoredJointSigns ? irb4600RobotSystemJointValues(stored) : stored;
            const auto* robot = runtime->robot(robotId);
            for(std::size_t j = 0; j < joints.size(); ++j) {
                robot->instance->setJoint(joints[j].dofIndex, values[j]);
            }
            ModelJointCoupling::update(*robot->instance);
            std::array<Eigen::Vector3d, 6> p, a;
            for(std::size_t j = 0; j < joints.size(); ++j) {
                const Eigen::Isometry3d frame = robot->instance->getLinkTransform(joints[j].parent) * joints[j].T_parent_joint;
                p[j] = frame.translation();
                a[j] = (frame.linear() * joints[j].axis_local).normalized();
                if(!p[j].allFinite() || !a[j].allFinite()) { return result; }
            }
            // ABB CAD axes are slightly nonideal: classify actual geometry, not
            // signs of q2/q3/q5 or the legacy ideal-DH offsets. J5 is the wrist centre.
            Eigen::Vector3d radial = a[1].cross(a[0]);
            const Eigen::Vector3d upper = p[2] - p[1], forearm = p[4] - p[2];
            if(radial.norm() < 0.5 || std::abs(a[1].dot(a[2])) < 0.99 ||
                upper.norm() < 1.0e-6 || forearm.norm() < 1.0e-6) { return result; }
            radial.normalize();
            const double outward = radial.dot(p[1] - p[0]);
            if(std::abs(outward) < 1.0e-6) { return result; }
            if(outward < 0) { radial = -radial; }
            const auto sign = [](double value, double tolerance) {
                return value > tolerance ? 1 : value < -tolerance ? -1 : 0;
            };
            result.available = true;
            result.shoulder = sign(radial.dot(p[4] - p[0]), 1.0e-5);
            result.elbow = sign(a[1].dot(upper.normalized().cross(forearm.normalized())), 1.0e-5);
            result.wrist = sign(a[3].cross(a[5]).dot(a[4]), 1.0e-5);
            return result;
        };
    }

    CartesianMultiIkResult ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(
        const StoredMotionPlan& plan, const CartesianMultiIkOptions& options)
    {
        CartesianMultiIkResult result;
        result.source = plan;
        result.source.jointNames = options.model.jointNames;
        result.source.trajectory.points.clear();
        const auto cancelled = [&]() { return options.cancelled && options.cancelled(); };
        const auto invalid = [&](const std::string& message) {
            result.message = message; return result;
        };
        // Device proposals in cache-only mode are independent across poses.
        // Lift all legal turns and validate FK without solving predecessor seeds.
        const bool independentDevicePoints=options.cachedCandidatesOnly && !options.devicePoseCandidates.empty();
        if(!options.model.worldForwardKinematics || options.model.jointNames.size() != 6 ||
            options.lower.size() != 6 || options.upper.size() != 6 || plan.cartesianControlPoints.empty() ||
            (!options.parallelModels.empty() && options.parallelModels.size()!=6) ||
            (independentDevicePoints && (!options.deviceSeedSolver ||
                options.devicePoseCandidates.size()!=plan.cartesianControlPoints.points.size())) ||
            options.seedCount < 1 || options.seedCount > 4096 || options.maxIterations < 1 ||
            options.seedOffset < 0 || options.seedOffset > 100000000 ||
            options.maxCandidatesPerPoint < 1 || options.maxCandidatesPerPoint > 65536 ||
            !std::isfinite(options.positionTolerance) || options.positionTolerance <= 0 ||
            !std::isfinite(options.orientationTolerance) || options.orientationTolerance <= 0 ||
            !std::isfinite(options.duplicateTolerance) || options.duplicateTolerance <= 0) {
            return invalid("Multi IK requires actual FK, six joints, finite bounds and positive search settings.");
        }
        if(!options.parallelModels.empty()) {
            for(std::size_t lane=0; lane<options.parallelModels.size(); ++lane) {
                if(!options.parallelModels[lane].worldForwardKinematics)
                    return invalid("CPU IK lane " + std::to_string(lane) + " missing worldForwardKinematics callback.");
            }
        }
        for(std::size_t j = 0; j < 6; ++j) {
            if(!std::isfinite(options.lower[j]) || !std::isfinite(options.upper[j]) ||
                options.lower[j] > options.upper[j] || std::abs(options.lower[j]) > 1.0e6 ||
                std::abs(options.upper[j]) > 1.0e6) { return invalid("Invalid finite joint search range."); }
        }
        auto solver = options.model;
        solver.maxIterations = options.maxIterations;
        solver.stepSize = 1.0;
        solver.damping = 0.001;
        solver.tolerance = std::min(options.positionTolerance, options.orientationTolerance);
        const auto solveTrackingPose=[&](const Eigen::Matrix4d& desired,const std::vector<double>& seed,
                                         const CartesianIkOptions& base,std::size_t& attempts) {
            if(options.deviceSeedSolver) {
                auto roots=options.deviceSeedSolver({desired},{seed},base.maxIterations);
                ++attempts;IkAttempt result;
                if(!roots.empty() && roots[0].size()==6) {
                    const auto e=rigidPoseError(base.worldForwardKinematics(roots[0]).matrix().eval(),desired);
                    const double p=e.head<3>().norm(),r=e.tail<3>().norm();
                    // GPU roots may be approximate (good==2). Keep exact
                    // tolerances preferred, but retain a finite engineering
                    // root so downstream collision/continuity can choose it.
                    result.success=e.allFinite() && ((p<=options.positionTolerance && r<=options.orientationTolerance) || (p<=.02 && r<=.2));
                    result.joints=roots[0];result.errorNorm=e.norm();
                }
                return result;
            }
            if(options.parallelModels.empty()) {++attempts;return solveModelPose(desired,seed,base,&options);}
            std::atomic<bool> trackingStop{cancelled()};
            std::vector<std::future<IkAttempt>> jobs;
            // Lane zero preserves exact warm continuation. Other lanes search
            // a small deterministic neighbourhood to avoid a singular local basin.
            for(std::size_t lane=0;lane<6;++lane) {
                auto local=base;local.worldForwardKinematics=options.parallelModels[lane].worldForwardKinematics;
                local.worldGeometricJacobian=options.parallelModels[lane].worldGeometricJacobian;
                if(!local.worldForwardKinematics)
                    throw std::runtime_error("CPU IK lane " + std::to_string(lane) + " callback missing before dispatch");
                auto q=seed;
                if(lane && q.size()==6)q[lane-1]=std::clamp(q[lane-1]+(lane%2?.04:-.04),options.lower[lane-1],options.upper[lane-1]);
                CartesianMultiIkOptions gate;gate.positionTolerance=options.positionTolerance;gate.orientationTolerance=options.orientationTolerance;
                gate.cancelled=[&trackingStop](){return trackingStop.load();};
                jobs.push_back(std::async(std::launch::async,[desired,q,local,gate](){return solveModelPose(desired,q,local,&gate);}));
                ++attempts;
            }
            IkAttempt best;bool have=false;std::exception_ptr error;
            for(auto& job:jobs) {
                while(job.wait_for(std::chrono::milliseconds(2))!=std::future_status::ready)if(cancelled())trackingStop.store(true);
                try {
                    auto a=job.get();
                    if(!have && a.success){best=std::move(a);have=true;}
                    else if(!have && a.errorNorm<best.errorNorm)best=std::move(a);
                }catch(const std::bad_function_call&) {
                    trackingStop.store(true);
                    if(!error) error=std::make_exception_ptr(std::runtime_error("CPU IK lane callback threw std::bad_function_call"));
                }catch(...){trackingStop.store(true);if(!error)error=std::current_exception();}
            }
            if(error)std::rethrow_exception(error);
            return best;
        };
        const auto radicalInverse = [](int n, int base) {
            double value = 0, fraction = 1.0 / base;
            while(n > 0) { value += (n % base) * fraction; n /= base; fraction /= base; }
            return value;
        };
        const int primes[] = {2, 3, 5, 7, 11, 13};
        std::vector<std::vector<double>> turnHints;
        if(!options.cachedCandidatesOnly && options.planWholeTrajectoryTurns && plan.cartesianControlPoints.points.size()>1) {
            const auto started=std::chrono::steady_clock::now();
            std::vector<std::vector<double>> preview;
            std::size_t previewAttempts=0;
            auto warm=solver.seedJoints;
            auto fast=solver;fast.maxIterations=std::min(32,solver.maxIterations);
            for(std::size_t i=0;i<plan.cartesianControlPoints.points.size();++i) {
                if(cancelled() || std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>2.0)break;
                const auto desired=plan.cartesianControlPoints.points[i].tcpPose.matrix().eval();
                std::vector<double> q;
                if(i<options.preferredJoints.size())q=options.preferredJoints[i];
                if(q.size()!=6 && i<options.cachedCandidates.size() && !options.cachedCandidates[i].empty())q=options.cachedCandidates[i].front();
                bool valid=q.size()==6 && std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);});
                if(valid) {
                    const auto error=rigidPoseError(solver.worldForwardKinematics(q).matrix().eval(),desired);
                    valid=error.allFinite() && error.head<3>().norm()<=options.positionTolerance && error.tail<3>().norm()<=options.orientationTolerance;
                }
                if(!valid) {
                    if(warm.size()!=6)break;
                    const auto attempt=solveTrackingPose(desired,warm,fast,previewAttempts);
                    if(!attempt.success)break;
                    q=attempt.joints;
                }
                if(!preview.empty())for(std::size_t j=0;j<6;++j)q[j]=preview.back()[j]+std::remainder(q[j]-preview.back()[j],2*kPi);
                preview.push_back(q);warm=q;
                if(options.turnPlanningProgress && (i%32==0 || i+1==plan.cartesianControlPoints.points.size()))
                    options.turnPlanningProgress(i+1,plan.cartesianControlPoints.points.size());
            }
            if(preview.size()==plan.cartesianControlPoints.points.size()) {
                result.turnPlan=planTrajectoryTurns(preview,options.lower,options.upper,options.turnSegmentStarts,solver.seedJoints);
                if(result.turnPlan.success)turnHints=result.turnPlan.joints;
            } else result.turnPlan.message="whole-segment preview incomplete within bounded single-branch search; no turn plan certified";
            result.turnPlan.previewPoints=preview.size();result.turnPlan.previewSolveAttempts=previewAttempts;
            result.turnPlan.previewSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
            // Hints are not acceptance. Every shifted point below must pass actual
            // model FK, real limits, state/collision checks and the final graph.
        }
        std::vector<std::vector<double>> previousRoots;
        std::vector<double> previousAccepted;
        std::size_t solved = 0, total = 0, truncated = 0;
        for(std::size_t index = 0; index < plan.cartesianControlPoints.points.size(); ++index) {
            const auto pointStarted=std::chrono::steady_clock::now();
            const auto searchExpired=[&]() {
                return options.acceptCandidate && std::chrono::duration<double>(
                    std::chrono::steady_clock::now()-pointStarted).count()>=0.25;
            };
            if(cancelled()) { result.cancelled = true; break; }
            const auto& point = plan.cartesianControlPoints.points[index];
            CartesianIkLayer layer;
            layer.pointIndex = index; layer.time = point.time;
            bool accepted = false;
            const auto accept = [&](const CartesianIkCandidate& candidate) {
                if(options.acceptCandidate && options.acceptCandidate(index, candidate)) {
                    previousAccepted = candidate.joints; accepted = true;
                }
                return accepted;
            };
            Eigen::Matrix4d desired;
            if(!std::isfinite(point.time) || !rigidTarget(point.tcpPose.matrix(), desired)) {
                layer.message = "Invalid target pose/time.";
            } else {
                const bool expandBranches = options.expandEveryPoint || std::find(options.branchExpansionPoints.begin(),
                    options.branchExpansionPoints.end(), index) != options.branchExpansionPoints.end();
                const bool haveCached = index < options.cachedCandidates.size() && !options.cachedCandidates[index].empty() &&
                    options.cachedCandidates[index].size() <= 4096;
                bool reused = false;
                bool cacheNeedsRefresh = false;
                if(index<turnHints.size()) {
                    const auto& q=turnHints[index];
                    const auto actual=solver.worldForwardKinematics(q);
                    const auto error=rigidPoseError(actual.matrix().eval(),desired);
                    if(error.allFinite() && error.head<3>().norm()<=options.positionTolerance && error.tail<3>().norm()<=options.orientationTolerance) {
                        CartesianIkCandidate c;c.joints=q;c.positionError=error.head<3>().norm();c.orientationError=error.tail<3>().norm();
                        c.tcpPoseMatrix=nativeTcpPoseMatrix(actual);c.tcpPoseValid=actual.matrix().allFinite();
                        for(double angle:q)c.turns.push_back(static_cast<int>(std::floor((angle+kPi)/(2*kPi))));
                        if(options.classifyConfiguration)c.configuration=options.classifyConfiguration(q);
                        if(!options.acceptCandidate || accept(c)){layer.candidates.push_back(std::move(c));reused=true;}
                    }
                }
                // A turn-plan hint is a priority, never an exhaustive candidate set.
                // Merge all FK-validated cached branches even when that hint passed.
                // Otherwise a valid but wrong winding can hide the connected root.
                if(haveCached) {
                    for(const auto& q : options.cachedCandidates[index]) {
                        if(cancelled()) { result.cancelled=true; break; }
                        if(q.size()!=6){cacheNeedsRefresh=true;continue;}
                        bool inRange=true;
                        for(std::size_t j=0;j<6;++j)
                            inRange &= std::isfinite(q[j]) && q[j]>=options.lower[j] && q[j]<=options.upper[j];
                        if(!inRange){cacheNeedsRefresh=true;continue;}
                        const auto actual=solver.worldForwardKinematics(q);
                        const auto error=rigidPoseError(actual.matrix().eval(),desired);
                        if(!error.allFinite() || error.head<3>().norm()>options.positionTolerance ||
                            error.tail<3>().norm()>options.orientationTolerance){cacheNeedsRefresh=true;continue;}
                        const bool duplicate=std::any_of(layer.candidates.begin(),layer.candidates.end(),[&](const auto& other){
                            for(std::size_t j=0;j<6;++j)if(std::abs(other.joints[j]-q[j])>options.duplicateTolerance)return false;
                            return true;
                        });
                        if(duplicate)continue;
                        CartesianIkCandidate c; c.joints=q; c.positionError=error.head<3>().norm(); c.orientationError=error.tail<3>().norm();
                        c.tcpPoseMatrix=nativeTcpPoseMatrix(actual);c.tcpPoseValid=actual.matrix().allFinite();
                        for(double angle:q) c.turns.push_back(static_cast<int>(std::floor((angle+kPi)/(2*kPi))));
                        if(options.classifyConfiguration)c.configuration=options.classifyConfiguration(q);
                        layer.candidates.push_back(std::move(c));
                    }
                    reused=!layer.candidates.empty() && !cacheNeedsRefresh;
                }
                // Complete nearby equivalent windings before numerical expansion.
                // Some old checkpoints contain only a single selected winding.
                // Every lifted joint vector must pass the actual coupled-model FK;
                // limits and the normal collision/singularity gates are unchanged.
                const auto windingLimit=std::min<std::size_t>(4096,std::max(options.maxCandidatesPerPoint,layer.candidates.size()));
                // Prioritize wrist winding before combinations on other axes.
                const std::size_t windingAxes[]={5,3,0,1,2,4};
                for(const auto axis:windingAxes) {
                    if(layer.candidates.size()>=windingLimit){layer.truncated=true;break;}
                    const auto bases=layer.candidates.size();
                    for(std::size_t b=0;b<bases && layer.candidates.size()<windingLimit;++b) {
                        for(int direction:{-1,1}) {
                            if(cancelled()){result.cancelled=true;break;}
                            auto q=layer.candidates[b].joints;q[axis]+=direction*2*kPi;
                            if(q[axis]<options.lower[axis] || q[axis]>options.upper[axis])continue;
                            const bool duplicate=std::any_of(layer.candidates.begin(),layer.candidates.end(),[&](const auto& other){
                                for(std::size_t j=0;j<6;++j)if(std::abs(other.joints[j]-q[j])>options.duplicateTolerance)return false;
                                return true;
                            });
                            if(duplicate)continue;
                            const auto actual=solver.worldForwardKinematics(q);
                            const auto error=rigidPoseError(actual.matrix().eval(),desired);
                            if(!error.allFinite() || error.head<3>().norm()>options.positionTolerance || error.tail<3>().norm()>options.orientationTolerance)continue;
                            CartesianIkCandidate c;c.joints=q;c.positionError=error.head<3>().norm();c.orientationError=error.tail<3>().norm();
                            c.tcpPoseMatrix=nativeTcpPoseMatrix(actual);c.tcpPoseValid=actual.matrix().allFinite();
                            for(double angle:q)c.turns.push_back(static_cast<int>(std::floor((angle+kPi)/(2*kPi))));
                            if(options.classifyConfiguration)c.configuration=options.classifyConfiguration(q);
                            layer.candidates.push_back(std::move(c));
                            if(layer.candidates.size()>=windingLimit){layer.truncated=true;break;}
                        }
                        if(result.cancelled)break;
                    }
                    if(result.cancelled)break;
                }
                if(result.cancelled)break;
                if(reused && options.acceptCandidate && !accepted) {
                    if(!previousAccepted.empty())std::stable_sort(layer.candidates.begin(),layer.candidates.end(),[&](const auto& a,const auto& b) {
                        double da=0,db=0;for(std::size_t j=0;j<6;++j){da+=std::pow(a.joints[j]-previousAccepted[j],2);db+=std::pow(b.joints[j]-previousAccepted[j],2);}return da<db;
                    });
                    for(std::size_t i=0;i<layer.candidates.size();++i)if(accept(layer.candidates[i])) {
                        // Keep the other FK-valid cached roots for the global
                        // graph; passing one physical state is not path acceptance.
                        break;
                    }
                    // A failed cached branch must not suppress fresh search.
                    reused = accepted;
                }
                if((options.cachedCandidatesOnly && !independentDevicePoints) || (reused && !expandBranches)) {
                    previousRoots.clear();
                    for(const auto& c:layer.candidates) {
                        auto root=c.joints; for(auto& angle:root) angle=normalizeAngle(angle);
                        previousRoots.push_back(std::move(root));
                    }
                    layer.message=options.cachedCandidatesOnly ? (layer.candidates.empty()?"GPU proposals unresolved or rejected by actual FK/limits; no CPU IK attempted.":"GPU proposals FK/limits checked; no CPU IK attempted; collision validation pending.") : "Reused kinematic candidates; actual FK checked; collision validation pending.";
                } else {
                // Greedy acceptance controls fresh search, not retention. Roots
                // rejected by that prefix may connect through another global path.
                // Every retained root already passed FK/limits; physical gates
                // below the caller still decide whether it is a usable state.
                bool continued = false;
                std::size_t solveAttempts=0;
                std::vector<std::vector<double>> seeds;
                // Adjacent roots precede global exploration, not follow it.
                if(!independentDevicePoints && !previousRoots.empty()) seeds = previousRoots;
                const auto preferred = independentDevicePoints ? std::vector<double>{} : !previousAccepted.empty() ? previousAccepted :
                    index < options.preferredJoints.size() && !options.preferredJoints[index].empty() ? options.preferredJoints[index] :
                    options.acceptCandidate ? solver.seedJoints : std::vector<double>{};
                if(preferred.size()==6) {
                    bool valid=true;
                    for(std::size_t j=0;j<6;++j)
                        valid &= std::isfinite(preferred[j]) && preferred[j]>=options.lower[j] && preferred[j]<=options.upper[j];
                    if(valid) {
                        const auto local=solveTrackingPose(desired,preferred,solver,solveAttempts);
                        if(local.success) {
                            auto q=local.joints;
                            bool within=true;
                            for(std::size_t j=0;j<6;++j) {
                                q[j]=preferred[j]+std::remainder(q[j]-preferred[j],2*kPi);
                                within &= q[j]>=options.lower[j] && q[j]<=options.upper[j];
                            }
                            const auto actual=solver.worldForwardKinematics(q);
                            const auto error=rigidPoseError(actual.matrix().eval(),desired);
                            if(within && error.allFinite() && error.head<3>().norm()<=options.positionTolerance &&
                                error.tail<3>().norm()<=options.orientationTolerance) {
                                CartesianIkCandidate c; c.joints=q; c.positionError=error.head<3>().norm(); c.orientationError=error.tail<3>().norm();
                                c.tcpPoseMatrix=nativeTcpPoseMatrix(actual);c.tcpPoseValid=actual.matrix().allFinite();
                                for(double angle:q)c.turns.push_back(static_cast<int>(std::floor((angle+kPi)/(2*kPi))));
                                if(options.classifyConfiguration)c.configuration=options.classifyConfiguration(q);
                                const bool duplicate=std::any_of(layer.candidates.begin(),layer.candidates.end(),[&](const auto& other){
                                    for(std::size_t j=0;j<6;++j)if(std::abs(other.joints[j]-q[j])>options.duplicateTolerance)return false;
                                    return true;
                                });
                                continued=!options.acceptCandidate || accept(c);
                                if(!duplicate)layer.candidates.push_back(std::move(c));
                            }
                        }
                    }
                }
                if(!continued || expandBranches) {
                    if(options.acceptCandidate && preferred.size()==6)
                        for(std::size_t j=0;j<6;++j)for(double sign:{-1.0,1.0}) {
                            auto seed=preferred;seed[j]=std::clamp(seed[j]+sign*0.08,options.lower[j],options.upper[j]);seeds.push_back(std::move(seed));
                        }
                    if(index<options.neighbourSeeds.size())
                        for(const auto& seed:options.neighbourSeeds[index])
                            if(seed.size()==6 && std::all_of(seed.begin(),seed.end(),[](double q){return std::isfinite(q);}))seeds.push_back(seed);
                }
                if(!independentDevicePoints && (!continued || expandBranches) && solver.seedJoints.size() == 6 && std::all_of(solver.seedJoints.begin(), solver.seedJoints.end(),
                    [](double value) { return std::isfinite(value); })) { seeds.push_back(solver.seedJoints); }
                const bool devicePrecomputed=options.deviceSeedSolver && index<options.devicePoseCandidates.size();
                for(int n = 1; !devicePrecomputed && (!continued || expandBranches) && n <= options.seedCount; ++n) {
                    std::vector<double> seed(6);
                    for(int j = 0; j < 6; ++j) { seed[j] = -kPi + 2 * kPi * radicalInverse(n + options.seedOffset, primes[j]); }
                    seeds.push_back(std::move(seed));
                }
                std::vector<std::vector<double>> roots;
                for(const auto& candidate:layer.candidates) {
                    auto root=candidate.joints;
                    for(auto& q:root)q=normalizeAngle(q);
                    // Expand cached branches into their legal unwrapped representations too.
                    if(expandBranches)seeds.push_back(root);
                }
                if(continued && !expandBranches) seeds.clear();
                const std::size_t precomputedBegin=seeds.size();
                if(devicePrecomputed && (!continued || expandBranches)) {
                    const auto& ready=options.devicePoseCandidates[index];
                    seeds.insert(seeds.end(),ready.begin(),ready.end());
                }
                const std::size_t precomputedEnd=seeds.size();
                std::vector<std::vector<double>> attemptedSeeds;
                if(solveAttempts>0)attemptedSeeds.push_back(preferred);
                // Solve independent numerical seeds in six private model lanes.
                // Consume roots in ORIGINAL seed order. Mutable callbacks, lifting,
                // collision and predecessor selection never execute on these lanes.
                std::vector<IkAttempt> seedWave;
                std::size_t waveBegin=0, waveEnd=0;
                for(std::size_t seedIndex=0;seedIndex<seeds.size();++seedIndex) {
                    const auto& seed=seeds[seedIndex];
                    if(cancelled()) { result.cancelled = true; break; }
                    const bool repeated=std::any_of(attemptedSeeds.begin(),attemptedSeeds.end(),[&](const auto& other){
                        if(seed.size()!=other.size())return false;
                        for(std::size_t j=0;j<seed.size();++j)
                            if(std::abs(std::remainder(seed[j]-other[j],2*kPi))>options.duplicateTolerance)return false;
                        return true;
                    });
                    if(repeated)continue;
                    if(((options.parallelModels.empty() || seedIndex>=waveEnd) && solveAttempts>=(options.acceptCandidate?128u:2048u)) || searchExpired()) { layer.truncated=true;break; }
                    attemptedSeeds.push_back(seed);
                    IkAttempt attempt;
                    if(seedIndex>=precomputedBegin && seedIndex<precomputedEnd) {
                        const auto e=rigidPoseError(solver.worldForwardKinematics(seed).matrix().eval(),desired);
                        attempt.success=e.allFinite() && e.head<3>().norm()<=options.positionTolerance && e.tail<3>().norm()<=options.orientationTolerance;
                        attempt.joints=seed;attempt.errorNorm=e.norm();
                    }
                    else if(options.deviceSeedSolver) {
                        if(seedIndex>=waveEnd) {
                            waveBegin=seedIndex;
                            waveEnd=std::min(seeds.size(),seedIndex+std::min<std::size_t>(128,(options.acceptCandidate?128u:2048u)-solveAttempts));
                            if(seedIndex<precomputedBegin)waveEnd=std::min(waveEnd,precomputedBegin);
                            std::vector<std::vector<double>> batch(seeds.begin()+waveBegin,seeds.begin()+waveEnd);
                            auto roots=options.deviceSeedSolver(std::vector<Eigen::Matrix4d>(batch.size(),desired),batch,solver.maxIterations);
                            if(roots.size()!=batch.size())throw std::runtime_error("GPU seed output shape mismatch");
                            seedWave.assign(batch.size(),IkAttempt{});solveAttempts+=batch.size();
                            for(std::size_t k=0;k<roots.size();++k)if(roots[k].size()==6) {
                                const auto e=rigidPoseError(solver.worldForwardKinematics(roots[k]).matrix().eval(),desired);
                                const double p=e.head<3>().norm(),r=e.tail<3>().norm();
                                seedWave[k].success=e.allFinite() && ((p<=options.positionTolerance && r<=options.orientationTolerance) || (p<=.02 && r<=.2));
                                seedWave[k].joints=std::move(roots[k]);seedWave[k].errorNorm=e.norm();
                            }
                        }
                        attempt=seedWave[seedIndex-waveBegin];
                    }
                    else if(options.parallelModels.empty()){++solveAttempts;attempt=solveModelPose(desired,seed,solver,&options);}
                    else {
                        if(seedIndex>=waveEnd) {
                            waveBegin=seedIndex;
                            const auto available=(options.acceptCandidate?128u:2048u)-solveAttempts;
                            waveEnd=std::min(seeds.size(),seedIndex+std::min<std::size_t>(6,available));
                            seedWave.resize(waveEnd-waveBegin);
                            std::atomic<bool> waveStop{cancelled()};
                            std::vector<std::future<IkAttempt>> jobs;
                            for(std::size_t k=waveBegin;k<waveEnd;++k) {
                                ++solveAttempts;
                                auto privateSolver=solver;
                                privateSolver.worldForwardKinematics=options.parallelModels[k-waveBegin].worldForwardKinematics;
                                privateSolver.worldGeometricJacobian=options.parallelModels[k-waveBegin].worldGeometricJacobian;
                                CartesianMultiIkOptions privateOptions;
                                privateOptions.positionTolerance=options.positionTolerance;
                                privateOptions.orientationTolerance=options.orientationTolerance;
                                privateOptions.cancelled=[&waveStop](){return waveStop.load();};
                                privateOptions.progress={};privateOptions.layerReady={};privateOptions.acceptCandidate={};
                                privateOptions.turnPlanningProgress={};privateOptions.classifyConfiguration={};
                                jobs.push_back(std::async(std::launch::async,[&,k,privateSolver,privateOptions]() {
                                    return solveModelPose(desired,seeds[k],privateSolver,&privateOptions);
                                }));
                            }
                            std::exception_ptr waveError;
                            for(std::size_t k=0;k<jobs.size();++k) {
                                while(jobs[k].wait_for(std::chrono::milliseconds(2))!=std::future_status::ready)
                                    if(cancelled() || searchExpired())waveStop.store(true);
                                try{seedWave[k]=jobs[k].get();}catch(...){waveStop.store(true);if(!waveError)waveError=std::current_exception();}
                            }
                            if(waveError)std::rethrow_exception(waveError);
                        }
                        attempt=seedWave[seedIndex-waveBegin];
                    }
                    if(!attempt.success) { continue; }
                    auto root = attempt.joints;
                    for(auto& q : root) { q = normalizeAngle(q); }
                    const bool duplicate = std::any_of(roots.begin(), roots.end(), [&](const auto& other) {
                        for(std::size_t j = 0; j < 6; ++j) {
                            if(std::abs(std::remainder(root[j] - other[j], 2 * kPi)) > options.duplicateTolerance) { return false; }
                        }
                        return true;
                    });
                    if(duplicate) { continue; }
                    // A singular pose can have an infinite family: retain a bounded numerical sample.
                    if(roots.size() >= 64) { layer.truncated = true; break; }
                    roots.push_back(root);
                    std::vector<double> lifted(6);
                    std::vector<int> turns(6);
                    std::function<void(std::size_t)> expand = [&](std::size_t j) {
                        if(cancelled() || layer.truncated) { return; }
                        if(searchExpired()){layer.truncated=true;return;}
                        if(accepted) return;
                        if(j < 6) {
                            const int first = static_cast<int>(std::ceil((options.lower[j] - root[j] - 1.0e-10) / (2 * kPi)));
                            const int last = static_cast<int>(std::floor((options.upper[j] - root[j] + 1.0e-10) / (2 * kPi)));
                            std::vector<int> legalTurns;
                            for(int turn=first;turn<=last;++turn) legalTurns.push_back(turn);
                            if(options.acceptCandidate && preferred.size()==6)
                                std::stable_sort(legalTurns.begin(),legalTurns.end(),[&](int a,int b){
                                    return std::abs(root[j]+2*kPi*a-preferred[j]) < std::abs(root[j]+2*kPi*b-preferred[j]);
                                });
                            for(int turn : legalTurns) {
                                if(layer.truncated || accepted || cancelled()) break;
                                lifted[j] = std::clamp(root[j] + 2 * kPi * turn, options.lower[j], options.upper[j]);
                                turns[j] = static_cast<int>(std::floor((lifted[j] + kPi) / (2 * kPi)));
                                expand(j + 1);
                            }
                            return;
                        }
                        const auto actualPose = solver.worldForwardKinematics(lifted);
                        const auto actual = actualPose.matrix().eval();
                        if(!actual.allFinite()) { return; }
                        const auto error = rigidPoseError(actual, desired);
                        if(error.head<3>().norm() > options.positionTolerance ||
                            error.tail<3>().norm() > options.orientationTolerance) { return; }
                        const bool duplicate=std::any_of(layer.candidates.begin(),layer.candidates.end(),[&](const auto& other){
                            for(std::size_t k=0;k<6;++k)if(std::abs(other.joints[k]-lifted[k])>options.duplicateTolerance)return false;
                            return true;
                        });
                        if(duplicate)return;
                        if(layer.candidates.size() >= options.maxCandidatesPerPoint) { layer.truncated = true; return; }
                        CartesianIkCandidate candidate;
                        candidate.joints=lifted;candidate.turns=turns;
                        candidate.positionError=error.head<3>().norm();
                        candidate.orientationError=error.tail<3>().norm();
                        candidate.tcpPoseMatrix=nativeTcpPoseMatrix(actualPose);candidate.tcpPoseValid=true;
                        layer.candidates.push_back(std::move(candidate));
                        if(options.classifyConfiguration) {
                            layer.candidates.back().configuration = options.classifyConfiguration(lifted);
                        }
                        accept(layer.candidates.back());
                    };
                    expand(0);
                    if(layer.truncated || accepted) { break; }
                }
                if(!continued || expandBranches) previousRoots = std::move(roots);
                layer.seedAttempts=solveAttempts;
                std::sort(layer.candidates.begin(), layer.candidates.end(), [](const auto& a, const auto& b) {
                    const int aid = a.configuration.stableId(), bid = b.configuration.stableId();
                    if(aid != bid) { return (aid == 0 ? 9 : aid) < (bid == 0 ? 9 : bid); }
                    if(aid != 0 && a.turns != b.turns) { return a.turns < b.turns; }
                    return a.joints < b.joints;
                });
                layer.message = expandBranches ? "Expanded branches retaining cached roots; collision validation pending." : continued ? "Continued previous joint solution; collision validation pending." : layer.candidates.empty() ? "No valid root found within search budget/range." :
                    (layer.truncated ? "Candidate budget reached; partial enumeration." : "Numerical candidates; completeness not guaranteed.");
                }
            }
            if(result.cancelled || cancelled()) { result.cancelled = true; break; }
            if(!layer.candidates.empty()) { ++solved; }
            if(layer.truncated) { ++truncated; }
            total += layer.candidates.size();
            if(options.layerReady) options.layerReady(layer);
            result.layers.push_back(std::move(layer));
            if(options.progress) { options.progress(index + 1, plan.cartesianControlPoints.points.size()); }
        }
        result.success = !result.cancelled && solved == plan.cartesianControlPoints.points.size();
        std::ostringstream summary;
        summary << (result.cancelled ? "Cancelled. " : "Search finished. ") << solved << "/"
            << plan.cartesianControlPoints.points.size() << " points, " << total << " candidates, "
            << truncated << " truncated layers. Numerical search; completeness is not guaranteed.";
        result.message = summary.str();
        return result;
    }

    bool ProjectTrajectoryInverseKinematics::selectMultiIkTrajectory(const CartesianMultiIkResult& result,
        const std::vector<std::size_t>& selections, StoredMotionPlan& plan, std::string& error)
    {
        if(result.cancelled || result.layers.empty() || selections.size() != result.layers.size() ||
            result.layers.size() != result.source.cartesianControlPoints.points.size()) {
            error = "Incomplete multi IK result; every control point requires a selected solution."; return false;
        }
        StoredMotionPlan selected = result.source;
        selected.trajectory.points.clear();
        for(std::size_t i = 0; i < result.layers.size(); ++i) {
            const auto& layer = result.layers[i];
            if(layer.pointIndex != i || selections[i] >= layer.candidates.size()) {
                error = "Missing solution at control point " + std::to_string(i + 1); return false;
            }
            robottrajectory::TimedJointPoint point;
            point.time = layer.time;
            point.q = layer.candidates[selections[i]].joints;
            selected.trajectory.points.push_back(std::move(point));
        }
        selected.trajectory.interpolation = robottrajectory::TrajectoryInterpolation::Linear;
        plan = std::move(selected);
        return true;
    }

}

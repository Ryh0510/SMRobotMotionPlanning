#include <ProjectMotionPlanning/CoordinatedInverseKinematics.h>
#include "GpuBaffleSearch.h"
#include <SimulationRuntime/ProjectSimulationRuntime.h>
#include <SimulationProject/ProjectDocument.h>
#include <RobotInstance/RobotInstance.h>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace motion_planning {
namespace {
std::vector<const robot::RobotJoint*> chain(const robot::RobotModel& model, std::string link) {
    if(!model.links.count(link)) throw std::invalid_argument("Unknown kinematic link: " + link);
    std::vector<const robot::RobotJoint*> result;
    std::set<std::string> seen;
    while(link != model.root) {
        if(!seen.insert(link).second) throw std::invalid_argument("Cyclic model");
        const robot::RobotJoint* parent = nullptr;
        for(const auto& j : model.joints) if(j.child == link) {
            if(parent) throw std::invalid_argument("Ambiguous parent link");
            parent = &j;
        }
        if(!parent || parent->isLoop) throw std::invalid_argument("Unsupported kinematic chain");
        if(parent->type != robot::JointType::Fixed) {
            if(parent->type != robot::JointType::Revolute && parent->type != robot::JointType::Prismatic)
                throw std::invalid_argument("Unsupported movable joint: " + parent->name);
        }
        result.push_back(parent);
        link = parent->parent;
    }
    std::reverse(result.begin(), result.end());
    return result;
}
struct Snapshot {
    robot::RobotModel model;
    robotinstance::RobotInstance instance;
    explicit Snapshot(const robotinstance::RobotInstance& source)
        : model(source.getModel()), instance(model) {
        instance.setBaseTransform(source.getState().baseTransform);
        instance.setJoints(source.getState().q);
        instance.update();
    }
};
}
CoordinatedIkModel ProjectCoordinatedKinematics::snapshot(const robotinstance::RobotInstance& source,
    const std::string& robotId, const std::string& tcpLink, const std::string& workpieceLink) {
    const auto& model = source.getModel();
    if(!model.isTree() || std::any_of(model.joints.begin(), model.joints.end(), [](const auto& j){ return j.isLoop; }))
        throw std::invalid_argument("Coordinated IK requires a tree model");
    const auto arm = chain(model, tcpLink), external = chain(model, workpieceLink);
    const auto movable = [](const auto* joint) { return joint->type != robot::JointType::Fixed; };
    const auto armJointCount = std::count_if(arm.begin(), arm.end(), movable);
    if(armJointCount < 6 || std::none_of(external.begin(), external.end(), movable))
        throw std::invalid_argument("Bind a TCP chain with at least six joints and a moving workpiece chain");
    CoordinatedIkModel out;
    out.robotId = robotId; out.tcpLink = tcpLink; out.workpieceLink = workpieceLink;
    out.armJointCount = armJointCount;
    std::vector<std::size_t> indices;
    std::set<int> distinct;
    auto add = [&](const robot::RobotJoint* j) {
        if(j->dofIndex < 0 || !distinct.insert(j->dofIndex).second)
            throw std::invalid_argument("TCP and workpiece must have independent movable branches");
        if(!j->hasPositionLimits || j->continuous || !std::isfinite(j->lowerPositionLimit) ||
            !std::isfinite(j->upperPositionLimit) || j->lowerPositionLimit >= j->upperPositionLimit)
            throw std::invalid_argument("Provide finite joint travel bounds for: " + j->name);
        JointBound b;
        b.lower = j->lowerPositionLimit; b.upper = j->upperPositionLimit;
        b.maxVelocity = j->hasVelocityLimit ? j->maxVelocity : 0;
        b.maxAcceleration = j->hasAccelerationLimit ? j->maxAcceleration : 0;
        out.jointNames.push_back(j->name); out.bounds.push_back(b);
        indices.push_back(static_cast<std::size_t>(j->dofIndex));
        out.seed.push_back(source.getState().q.at(j->dofIndex));
    };
    for(auto* j : arm) if(movable(j)) add(j);
    for(auto* j : external) if(movable(j)) add(j);
    auto state = std::make_shared<Snapshot>(source);
    out.forward = [state, indices, tcpLink, workpieceLink](const std::vector<double>& q) {
        if(q.size() != indices.size()) throw std::invalid_argument("Coordinated FK size mismatch");
        for(std::size_t i = 0; i < q.size(); ++i) {
            if(!std::isfinite(q[i])) throw std::invalid_argument("Nonfinite coordinated coordinate");
            state->instance.setJoint(indices[i], q[i]);
        }
        state->instance.update();
        return CoordinatedFrames{state->instance.getLinkTransform(tcpLink), state->instance.getLinkTransform(workpieceLink)};
    };
    if(indices.size() <= 16 && arm.size() + external.size() <= 64) {
        std::vector<double> deviceModel;
        const auto appendTransform = [&](const Eigen::Isometry3d& pose) {
            for(int row = 0; row < 3; ++row) {
                for(int col = 0; col < 4; ++col) deviceModel.push_back(pose.matrix()(row, col));
            }
        };
        appendTransform(source.getState().baseTransform);
        for(const auto& branch : {&arm, &external}) {
            for(const auto* joint : *branch) {
                appendTransform(joint->T_parent_joint);
                appendTransform(joint->T_joint_child);
                for(int axis = 0; axis < 3; ++axis) deviceModel.push_back(joint->axis_local[axis]);
                const int type = !movable(joint) ? 0 : joint->type == robot::JointType::Prismatic ? 2 : 1;
                deviceModel.push_back(type);
                const auto index = std::find(indices.begin(), indices.end(), static_cast<std::size_t>(joint->dofIndex));
                deviceModel.push_back(type ? static_cast<double>(std::distance(indices.begin(), index)) : 0.0);
            }
        }
        auto gpu = std::make_shared<detail::GpuBaffleSearch>();
        out.deviceForward = [gpu, model = std::move(deviceModel), split = static_cast<int>(arm.size()),
            dofs = indices.size()](const auto& rows) {
            std::vector<double> coordinates;
            coordinates.reserve(rows.size() * dofs);
            for(const auto& row : rows) {
                if(row.size() != dofs || !std::all_of(row.begin(), row.end(), [](double v) { return std::isfinite(v); })) {
                    throw std::invalid_argument("Invalid coordinated GPU coordinates");
                }
                coordinates.insert(coordinates.end(), row.begin(), row.end());
            }
            const auto flat = gpu->coordinatedForward(model, split, static_cast<int>(dofs), coordinates);
            std::vector<CoordinatedFrames> result(rows.size());
            for(std::size_t i = 0; i < rows.size(); ++i) {
                for(int row = 0; row < 3; ++row) {
                    for(int col = 0; col < 4; ++col) {
                        result[i].worldTcp.matrix()(row, col) = flat[i * 24 + row * 4 + col];
                        result[i].worldWorkpiece.matrix()(row, col) = flat[i * 24 + 12 + row * 4 + col];
                    }
                }
            }
            return result;
        };
    }
    return out;
}

CoordinatedIkModel ProjectCoordinatedKinematics::create(const simulation_project::ProjectDocument& document,
    const std::filesystem::path& basePath, const std::string& robotId,
    const std::string& requestedTcp, const std::string& requestedWorkpiece, std::string& error) {
    try {
        simulation_runtime::ProjectSimulationRuntime runtime;
        const auto loaded = runtime.loadProject(document, basePath);
        if(!loaded.success) throw std::runtime_error(loaded.message);
        const auto* item = runtime.robot(robotId);
        if(!item || !item->instance) throw std::invalid_argument("Selected robot model is unavailable");
        auto tcp = requestedTcp, workpiece = requestedWorkpiece;
        if(tcp.empty() && item->model.links.count("panda_hand_tcp")) tcp = "panda_hand_tcp";
        if(workpiece.empty() && item->model.links.count("turntable_workpiece")) workpiece = "turntable_workpiece";
        if(tcp.empty() || workpiece.empty())
            throw std::invalid_argument("No unambiguous coordinated binding; specify TCP and workpiece links (combined URDF)");
        auto result = snapshot(*item->instance, robotId, tcp, workpiece);
        error.clear(); return result;
    } catch(const std::exception& e) { error = e.what(); return {}; }
}
}

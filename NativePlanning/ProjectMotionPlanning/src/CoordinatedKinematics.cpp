#include <NativePlanning/ProjectMotionPlanning/CoordinatedInverseKinematics.h>
#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include <SimulationRuntime/ProjectSimulationRuntime.h>
#include <SimulationProject/ProjectDocument.h>
#include <RobotInstance/RobotInstance.h>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include "CudaSeedSolver.h"

namespace rws_native_planning {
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
            result.push_back(parent);
        }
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
        if(ModelJointCoupling::binding(source.getModel()))
            throw std::invalid_argument("Coupled model requires an explicit coordinated coordinate mapping");
        instance.setBaseTransform(source.getState().baseTransform);
        instance.setJoints(source.getState().q);
        ModelJointCoupling::update(instance);
    }
};
}
CoordinatedIkModel ProjectCoordinatedKinematics::snapshot(const robotinstance::RobotInstance& source,
    const std::string& robotId, const std::string& tcpLink, const std::string& workpieceLink) {
    const auto& model = source.getModel();
    if(!model.isTree() || std::any_of(model.joints.begin(), model.joints.end(), [](const auto& j){ return j.isLoop; }))
        throw std::invalid_argument("Coordinated IK requires a tree model");
    const auto arm = chain(model, tcpLink), external = chain(model, workpieceLink);
    if(arm.size() < 6 || external.empty())
        throw std::invalid_argument("Bind a TCP chain with at least six joints and a moving workpiece chain");
    CoordinatedIkModel out;
    out.robotId = robotId; out.tcpLink = tcpLink; out.workpieceLink = workpieceLink;
    out.armJointCount = arm.size();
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
    for(auto* j : arm) add(j);
    for(auto* j : external) add(j);
    auto state = std::make_shared<Snapshot>(source);
    out.forward = [state, indices, tcpLink, workpieceLink](const std::vector<double>& q) {
        if(q.size() != indices.size()) throw std::invalid_argument("Coordinated FK size mismatch");
        for(std::size_t i = 0; i < q.size(); ++i) {
            if(!std::isfinite(q[i])) throw std::invalid_argument("Nonfinite coordinated coordinate");
            state->instance.setJoint(indices[i], q[i]);
        }
        ModelJointCoupling::update(state->instance);
        return CoordinatedFrames{state->instance.getLinkTransform(tcpLink), state->instance.getLinkTransform(workpieceLink)};
    };
    if(indices.size()<=16) {
        std::vector<double> entries,base;
        const auto append=[](auto& values,const Eigen::Isometry3d& pose) {
            for(int r=0;r<4;++r)for(int c=0;c<4;++c)values.push_back(pose.matrix()(r,c));
        };
        const auto appendChain=[&](std::string link) {
            std::vector<const robot::RobotJoint*> joints;
            while(link!=model.root) {
                const robot::RobotJoint* parent=nullptr;
                for(const auto& joint:model.joints)if(joint.child==link){parent=&joint;break;}
                if(!parent)throw std::invalid_argument("Incomplete CUDA chain");
                joints.push_back(parent);link=parent->parent;
            }
            std::reverse(joints.begin(),joints.end());
            for(const auto* joint:joints) {
                append(entries,joint->T_parent_joint);append(entries,joint->T_joint_child);
                for(int i=0;i<3;++i)entries.push_back(joint->axis_local[i]);
                const int type=joint->type==robot::JointType::Fixed?0:joint->type==robot::JointType::Prismatic?2:1;
                entries.push_back(type);
                const auto found=std::find(indices.begin(),indices.end(),std::size_t(joint->dofIndex));
                if(type && found==indices.end())throw std::invalid_argument("Unknown CUDA coordinate");
                entries.push_back(type?std::distance(indices.begin(),found):0);
            }
        };
        appendChain(tcpLink);const int split=int(entries.size()/37);appendChain(workpieceLink);
        append(base,source.getState().baseTransform);
        if(entries.size()/37<=64) out.deviceForward=[entries,base,split,n=indices.size()](const auto& rows) {
            std::vector<double> coordinates;
            for(const auto& q:rows) {
                if(q.size()!=n || !std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);}))
                    throw std::invalid_argument("Invalid coordinated GPU coordinates");
                coordinates.insert(coordinates.end(),q.begin(),q.end());
            }
            const auto flat=detail::CudaSeedSolver::coordinatedForward(entries,base,split,int(n),coordinates);
            std::vector<CoordinatedFrames> result(rows.size());
            for(std::size_t i=0;i<rows.size();++i)for(int r=0;r<4;++r)for(int c=0;c<4;++c) {
                result[i].worldTcp.matrix()(r,c)=flat[i*32+r*4+c];
                result[i].worldWorkpiece.matrix()(r,c)=flat[i*32+16+r*4+c];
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

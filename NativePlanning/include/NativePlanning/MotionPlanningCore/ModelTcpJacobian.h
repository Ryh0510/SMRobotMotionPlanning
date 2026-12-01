#pragma once
#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include <RobotInstance/RobotInstance.h>
#include <array>
#include <set>

namespace rws_native_planning {
// Reuses the actual model's FK state. One context belongs to one robot instance;
// invoke immediately after FK at the requested q, never concurrently.
class ModelTcpJacobian {
public:
    using Matrix = Eigen::Matrix<double,6,6>;
    ModelTcpJacobian(const robotinstance::RobotInstance& instance,
        const std::vector<std::string>& names,const std::string& tcpLink)
        : m_instance(instance),m_binding(ModelJointCoupling::binding(instance.getModel())) {
        const auto& model=instance.getModel();
        if(names.size()!=6 || !model.isTree() || !model.linkNameToIndex.count(tcpLink))return;
        std::set<int> selected;
        for(int i=0;i<6;++i) {
            const auto it=model.jointNameToIndex.find(names[i]);
            if(it==model.jointNameToIndex.end())return;
            const auto& joint=model.joints[it->second];
            if(joint.dofIndex<0 || joint.type!=robot::JointType::Revolute || !selected.insert(joint.dofIndex).second)return;
            m_dofs[i]=joint.dofIndex;
        }
        std::string link=tcpLink;
        std::set<std::string> seen;
        while(link!=model.root) {
            if(!seen.insert(link).second)return;
            const robot::RobotJoint* parent=nullptr;
            for(const auto& joint:model.joints)if(joint.child==link) {
                if(parent || joint.isLoop)return;
                parent=&joint;
            }
            if(!parent)return;
            if(parent->type!=robot::JointType::Fixed) {
                if(parent->type!=robot::JointType::Revolute || parent->dofIndex<0 ||
                    !parent->axis_local.allFinite() || std::abs(parent->axis_local.norm()-1)>1e-8)return;
                Entry entry;entry.joint=parent;
                entry.parentIndex=model.linkNameToIndex.at(parent->parent);
                for(int c=0;c<6;++c)entry.weights[c]=m_binding?
                    m_binding->differential()(parent->dofIndex,m_dofs[c]):double(parent->dofIndex==m_dofs[c]);
                m_chain.push_back(entry);
            }
            link=parent->parent;
        }
        m_valid=true;
    }
    bool evaluate(const std::vector<double>& q,const Eigen::Isometry3d& tcp,Matrix& jacobian) const {
        if(!m_valid || q.size()!=6)return false;
        const auto& state=m_instance.getState();
        for(int c=0;c<6;++c)if(state.q.at(m_dofs[c])!=q[c])return false;
        jacobian.setZero();
        for(const auto& entry:m_chain) {
            const Eigen::Isometry3d joint=state.linkWorldTransforms.at(entry.parentIndex)*entry.joint->T_parent_joint;
            const Eigen::Vector3d axis=joint.linear()*entry.joint->axis_local;
            Eigen::Matrix<double,6,1> column;
            column.head<3>()=axis.cross(tcp.translation()-joint.translation());
            column.tail<3>()=axis;
            for(int c=0;c<6;++c)if(entry.weights[c]!=0)jacobian.col(c).noalias()+=entry.weights[c]*column;
        }
        return jacobian.allFinite();
    }
    bool supported() const {return m_valid;}
private:
    struct Entry {const robot::RobotJoint* joint;std::size_t parentIndex;std::array<double,6> weights;};
    const robotinstance::RobotInstance& m_instance;
    ModelJointCoupling::Binding m_binding;
    std::array<int,6> m_dofs{};
    std::vector<Entry> m_chain;
    bool m_valid=false;
};
}

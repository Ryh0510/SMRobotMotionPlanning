#pragma once
#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include <RobotInstance/RobotInstance.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <set>
#include <stdexcept>
#include <vector>

namespace rws_native_planning {
// An immutable, actual-model serial TCP chain. Each solver owns its scratch
// axes/origins; no live scene, robot instance or process-global state is touched.
// A caller must validate this chain against actual-model FK/Jacobian before use.
class ModelChainKinematics {
public:
    using Matrix = Eigen::Matrix<double,6,6>;
    ModelChainKinematics(const robotinstance::RobotInstance& instance,
        const std::vector<std::string>& names,const std::string& link,
        const Eigen::Isometry3d& linkFromTcp) : m_tool(linkFromTcp) {
        const auto& model=instance.getModel();
        if(names.size()!=6 || !model.isTree() || !model.linkNameToIndex.count(link))
            throw std::invalid_argument("TCP fast chain requires a six-axis tree");
        for(const auto& j:model.joints)if(j.isLoop)
            throw std::invalid_argument("Loop kinematics require the original solver");
        std::array<int,6> dofs;
        std::set<int> distinct;
        auto control=instance.getState().q;
        for(int c=0;c<6;++c) {
            const auto found=model.jointNameToIndex.find(names[c]);
            if(found==model.jointNameToIndex.end())throw std::invalid_argument("Unknown joint");
            const auto& j=model.joints.at(found->second);
            if(j.type!=robot::JointType::Revolute || j.dofIndex<0 ||
                !distinct.insert(j.dofIndex).second)throw std::invalid_argument("Unsupported joint");
            dofs[c]=j.dofIndex;control.at(dofs[c])=0;
        }
        const auto binding=ModelJointCoupling::binding(model);
        const auto offset=binding?binding->chainCoordinates(control):control;
        std::string current=link;
        std::set<std::string> seen;
        while(current!=model.root) {
            if(!seen.insert(current).second)throw std::invalid_argument("Cyclic chain");
            const robot::RobotJoint* parent=nullptr;
            for(const auto& j:model.joints)if(j.child==current) {
                if(parent)throw std::invalid_argument("Ambiguous parent");
                parent=&j;
            }
            if(!parent || (parent->type!=robot::JointType::Fixed &&
                           parent->type!=robot::JointType::Revolute))
                throw std::invalid_argument("Unsupported TCP chain");
            Entry e;e.parent=parent->T_parent_joint;e.child=parent->T_joint_child;
            e.axis=parent->axis_local;e.movable=parent->type==robot::JointType::Revolute;
            if(!rigid(e.parent) || !rigid(e.child))throw std::invalid_argument("Nonrigid joint frame");
            if(e.movable) {
                if(parent->dofIndex<0 || !e.axis.allFinite() || std::abs(e.axis.norm()-1)>1e-10)
                    throw std::invalid_argument("Invalid chain axis");
                e.offset=offset.at(parent->dofIndex);
                for(int c=0;c<6;++c)e.weights[c]=binding?
                    binding->differential()(parent->dofIndex,dofs[c]):double(parent->dofIndex==dofs[c]);
                if(!std::isfinite(e.offset))throw std::invalid_argument("Nonfinite chain offset");
                for(double v:e.weights)if(!std::isfinite(v))throw std::invalid_argument("Nonfinite coupling");
            }
            m_chain.push_back(e);current=parent->parent;
        }
        std::reverse(m_chain.begin(),m_chain.end());
        m_base=instance.getState().baseTransform;
        if(!rigid(m_base) || !rigid(m_tool))throw std::invalid_argument("Nonrigid TCP/base");
        m_origins.resize(m_chain.size());m_axes.resize(m_chain.size());
    }
    Eigen::Isometry3d forward(const std::vector<double>& q) {
        if(q.size()!=6 || !std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);}))
            throw std::invalid_argument("Invalid chain coordinates");
        m_ready=false;auto pose=m_base;
        for(std::size_t k=0;k<m_chain.size();++k) {
            const auto& e=m_chain[k];pose=pose*e.parent;
            m_origins[k]=pose.translation();m_axes[k]=pose.linear()*e.axis;
            if(e.movable) {
                double angle=e.offset;for(int c=0;c<6;++c)angle+=e.weights[c]*q[c];
                pose=pose*Eigen::AngleAxisd(angle,e.axis);
            }
            pose=pose*e.child;
        }
        m_last=q;m_tcp=pose*m_tool;m_ready=true;return m_tcp;
    }
    bool jacobian(const std::vector<double>& q,const Eigen::Isometry3d& tcp,Matrix& out) const {
        if(!m_ready || q!=m_last || !tcp.matrix().isApprox(m_tcp.matrix(),1e-12))return false;
        out.setZero();
        for(std::size_t k=0;k<m_chain.size();++k) {
            const auto& e=m_chain[k];if(!e.movable)continue;
            Eigen::Matrix<double,6,1> column;
            column.head<3>()=m_axes[k].cross(tcp.translation()-m_origins[k]);
            column.tail<3>()=m_axes[k];
            for(int c=0;c<6;++c)if(e.weights[c]!=0)out.col(c).noalias()+=e.weights[c]*column;
        }
        return out.allFinite();
    }
    struct DeviceDescription {
        std::vector<double> fixed,axes,weights,offsets,base,tool;
        std::vector<int> movable;
    };
    DeviceDescription deviceDescription() const {
        if(m_chain.empty() || m_chain.size()>12)throw std::invalid_argument("GPU chain length unsupported");
        DeviceDescription d;
        const auto append=[](std::vector<double>& out,const Eigen::Isometry3d& t){for(int i=0;i<4;++i)for(int j=0;j<4;++j)out.push_back(t.matrix()(i,j));};
        auto child=Eigen::Isometry3d::Identity();
        for(const auto& e:m_chain){
            append(d.fixed,child*e.parent);child=e.child;
            for(int i=0;i<3;++i)d.axes.push_back(e.axis[i]);
            for(double v:e.weights)d.weights.push_back(v);
            d.offsets.push_back(e.offset);d.movable.push_back(e.movable?1:0);
        }
        append(d.base,m_base);append(d.tool,child*m_tool);return d;
    }
private:
    static bool rigid(const Eigen::Isometry3d& t) {
        return t.matrix().allFinite() && (t.linear().transpose()*t.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-10) &&
            std::abs(t.linear().determinant()-1)<1e-10 && t.matrix().row(3).isApprox(Eigen::RowVector4d(0,0,0,1),1e-10);
    }
    struct Entry {
        Eigen::Isometry3d parent,child;
        Eigen::Vector3d axis;
        std::array<double,6> weights{};
        double offset=0;bool movable=false;
    };
    std::vector<Entry> m_chain;
    Eigen::Isometry3d m_base,m_tool,m_tcp;
    std::vector<Eigen::Vector3d> m_origins,m_axes;
    std::vector<double> m_last;
    bool m_ready=false;
};
}

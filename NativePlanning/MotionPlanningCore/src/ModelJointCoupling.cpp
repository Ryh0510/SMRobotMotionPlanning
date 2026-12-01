#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include <RobotCore/RobotModel.h>
#include <RobotInstance/RobotInstance.h>
#include <Kinematics/Kinematics.h>
#include <Eigen/LU>
#include <nlohmann/json.hpp>
#include <tinyxml2.h>
#include <cmath>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace rws_native_planning
{
    namespace
    {
        std::mutex registryMutex;
        std::unordered_map<const robot::RobotModel*, std::weak_ptr<const ModelJointCoupling>> registry;

        int dof(const robot::RobotModel& model, const std::string& name)
        {
            const auto found = model.jointNameToIndex.find(name);
            if(found == model.jointNameToIndex.end())
                throw std::invalid_argument("Joint coupling refers to an unknown joint: " + name);
            const auto& joint = model.joints.at(found->second);
            if(joint.dofIndex < 0 || joint.isLoop || joint.type != robot::JointType::Revolute)
                throw std::invalid_argument("Joint coupling currently requires non-loop revolute joints: " + name);
            return joint.dofIndex;
        }

        ModelJointCoupling::Binding registerBinding(const robot::RobotModel& model, ModelJointCoupling::Binding value)
        {
            std::lock_guard<std::mutex> lock(registryMutex);
            for(auto it = registry.begin(); it != registry.end(); )
                if(it->second.expired()) it = registry.erase(it); else ++it;
            const auto found = registry.find(&model);
            const auto existing = found == registry.end() ? nullptr : found->second.lock();
            if(existing && (!value || existing->definition() != value->definition()))
                throw std::invalid_argument("Cannot change a live model's joint convention; reload the scene first.");
            if(existing) return existing;
            if(value) registry[&model] = value;
            else registry.erase(&model);
            return value;
        }
    }

    ModelJointCoupling::Binding ModelJointCoupling::load(
        const robot::RobotModel& model, const std::filesystem::path& urdf)
    {
        auto path = urdf;
        path += ".joint-coupling.json";
        bool required=false;
        std::ifstream source(urdf);
        if(!source) throw std::runtime_error("Cannot read robot source for joint coordinates.");
        const std::string xml((std::istreambuf_iterator<char>(source)),{});
        tinyxml2::XMLDocument description;
        if(description.Parse(xml.c_str())!=tinyxml2::XML_SUCCESS)
            throw std::invalid_argument("Invalid robot description while loading joint coordinates.");
        if(const auto* root=description.FirstChildElement("robot")) {
            if(const auto* declaration=root->FirstChildElement("rws_joint_coupling")) {
                const char* file=declaration->Attribute("definition");
                if(declaration->NextSiblingElement("rws_joint_coupling") || !file ||
                    std::string(file)!=path.filename().u8string() || declaration->IntAttribute("schema")!=1)
                    throw std::invalid_argument("Invalid required joint coupling declaration.");
                required=true;
            }
        }
        if(!std::filesystem::exists(path)) {
            if(required) throw std::invalid_argument("Robot requires a missing joint coupling definition: "+path.u8string());
            registerBinding(model, nullptr);
            return {};
        }
        std::ifstream input(path);
        if(!input) throw std::runtime_error("Cannot read joint coupling definition: " + path.u8string());
        nlohmann::json value; input >> value;
        if(value.at("schema") != 1 || value.at("model_name") != model.name ||
            value.at("units") != "radians" || !value.at("coordinate_convention").is_string() ||
            value.at("coordinate_convention").get<std::string>().empty())
            throw std::invalid_argument("Joint coupling schema/model/units/convention mismatch.");
        auto result = std::shared_ptr<ModelJointCoupling>(new ModelJointCoupling);
        const auto dimension = model.dof();
        result->m_matrix = Eigen::MatrixXd::Identity(dimension, dimension);
        result->m_offset = Eigen::VectorXd::Zero(dimension);
        result->m_definition = value.dump();
        result->m_convention = value.at("coordinate_convention").get<std::string>();
        // A full axis/origin contract prevents silently applying a sidecar to a
        // different robot or to a description whose kinematics have changed.
        const auto& expected = value.at("expected_joints");
        if(!expected.is_array() || expected.size() != dimension)
            throw std::invalid_argument("Joint coupling requires the complete movable-joint contract.");
        std::unordered_set<int> described;
        for(const auto& item : expected) {
            const auto name = item.at("name").get<std::string>();
            const int index = dof(model, name);
            if(!described.insert(index).second) throw std::invalid_argument("Duplicate joint contract.");
            const auto& joint = model.joints.at(model.jointNameToIndex.at(name));
            const auto axis = item.at("axis").get<std::vector<double>>();
            const auto xyz = item.at("origin_xyz_m").get<std::vector<double>>();
            const auto rpy = item.at("origin_rpy_rad").get<std::vector<double>>();
            if(axis.size()!=3 || xyz.size()!=3 || rpy.size()!=3)
                throw std::invalid_argument("Invalid joint contract vector.");
            const Eigen::Matrix3d rotation = (Eigen::AngleAxisd(rpy[2],Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(rpy[1],Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(rpy[0],Eigen::Vector3d::UnitX())).toRotationMatrix();
            if(joint.parent != item.at("parent") || joint.child != item.at("child") ||
                !joint.axis_local.isApprox(Eigen::Vector3d(axis[0],axis[1],axis[2]),1e-9) ||
                !joint.T_parent_joint.translation().isApprox(Eigen::Vector3d(xyz[0],xyz[1],xyz[2]),1e-9) ||
                !joint.T_parent_joint.linear().isApprox(rotation,1e-9))
                throw std::invalid_argument("Joint coupling model contract mismatch: " + name);
        }
        const auto& rows = value.at("chain_joints");
        if(!rows.is_array() || rows.empty()) throw std::invalid_argument("Empty joint coupling definition.");
        std::unordered_set<int> assigned;
        for(const auto& row : rows) {
            const int target = dof(model,row.at("joint").get<std::string>());
            if(!assigned.insert(target).second) throw std::invalid_argument("Duplicate joint coupling target.");
            result->m_matrix.row(target).setZero();
            result->m_offset[target] = row.value("offset_rad",0.0);
            const auto& terms = row.at("controller_terms");
            if(!terms.is_object() || terms.empty()) throw std::invalid_argument("Empty coupling terms.");
            for(auto it=terms.begin();it!=terms.end();++it)
                result->m_matrix(target,dof(model,it.key())) = it.value().get<double>();
        }
        if(!result->m_matrix.allFinite() || !result->m_offset.allFinite() ||
            !result->m_matrix.fullPivLu().isInvertible())
            throw std::invalid_argument("Joint coupling must be finite and invertible; dependent mimic axes are not independent controller axes.");
        return registerBinding(model,result);
    }

    ModelJointCoupling::Binding ModelJointCoupling::binding(const robot::RobotModel& model)
    {
        std::lock_guard<std::mutex> lock(registryMutex);
        const auto it=registry.find(&model);
        return it==registry.end()?nullptr:it->second.lock();
    }

    ModelJointCoupling::Binding ModelJointCoupling::copyBinding(
        const robot::RobotModel& source, const robot::RobotModel& destination)
    {
        const auto original=binding(source);
        // Each model owns a distinct registration token. A snapshot must not
        // prolong a registry entry for a source model that has been destroyed.
        Binding result=original?Binding(new ModelJointCoupling(*original)):nullptr;
        return registerBinding(destination,result);
    }

    std::vector<double> ModelJointCoupling::chainCoordinates(const std::vector<double>& controller) const
    {
        if(controller.size()!=static_cast<std::size_t>(m_matrix.cols())) throw std::invalid_argument("Coupled joint count mismatch.");
        const Eigen::Map<const Eigen::VectorXd> q(controller.data(),controller.size());
        const Eigen::VectorXd chain=m_matrix*q+m_offset;
        if(!q.allFinite() || !chain.allFinite()) throw std::invalid_argument("Non-finite coupled joint state.");
        return {chain.data(),chain.data()+chain.size()};
    }

    std::vector<double> ModelJointCoupling::controllerCoordinates(const std::vector<double>& chain) const
    {
        if(chain.size()!=static_cast<std::size_t>(m_matrix.rows())) throw std::invalid_argument("Coupled joint count mismatch.");
        const Eigen::Map<const Eigen::VectorXd> q(chain.data(),chain.size());
        const Eigen::VectorXd control=m_matrix.fullPivLu().solve(q-m_offset);
        if(!q.allFinite() || !control.allFinite()) throw std::invalid_argument("Non-finite coupled joint state.");
        return {control.data(),control.data()+control.size()};
    }

    void ModelJointCoupling::update(robotinstance::RobotInstance& instance)
    {
        const auto coupled=binding(instance.getModel());
        if(!coupled) { instance.update(); return; }
        // The prebuilt core exposes a const state view but owns a mutable state.
        // Evaluate in a private state; commit only after successful FK. Generalized
        // coordinates remain controller angles, including in getState()/exports.
        auto state=instance.getState();
        const auto controller=state.q;
        state.q=coupled->chainCoordinates(controller);
        kine::Kinematics::forward(instance.getModel(),state);
        state.q=controller;
        const_cast<robotruntime::RobotState&>(instance.getState())=std::move(state);
    }
}

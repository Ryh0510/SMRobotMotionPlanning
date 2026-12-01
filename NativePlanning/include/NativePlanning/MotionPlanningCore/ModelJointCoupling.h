#pragma once

#include <Eigen/Core>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace robot { class RobotModel; }
namespace robotinstance { class RobotInstance; }

namespace rws_native_planning
{
    // Model-level generalized coordinates: q_chain = A * q_controller + b.
    // The owning scene must keep this binding alive as long as its model is used.
    // No coupling is inferred from a robot name, axes, or an export format.
    class ModelJointCoupling final
    {
    public:
        using Binding = std::shared_ptr<const ModelJointCoupling>;
        static Binding load(const robot::RobotModel& model, const std::filesystem::path& urdf);
        static Binding copyBinding(const robot::RobotModel& source, const robot::RobotModel& destination);
        static Binding binding(const robot::RobotModel& model);
        static void update(robotinstance::RobotInstance& instance);

        std::vector<double> chainCoordinates(const std::vector<double>& controller) const;
        std::vector<double> controllerCoordinates(const std::vector<double>& chain) const;
        const std::string& definition() const { return m_definition; }
        const std::string& convention() const { return m_convention; }
        // Differential mapping, in model DOF order: dq_chain = A * dq_controller.
        const Eigen::MatrixXd& differential() const { return m_matrix; }

    private:
        Eigen::MatrixXd m_matrix;
        Eigen::VectorXd m_offset;
        std::string m_definition;
        std::string m_convention;
    };
}

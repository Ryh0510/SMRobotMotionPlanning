#pragma once
#include <NativePlanning/BaffleGeometry.h>
#include <SimulationRuntime/ProjectSimulationRuntime.h>
#include <nlohmann/json.hpp>
#include <memory>
namespace rws_native_planning {
struct WorkpieceBaffle {
    std::string objectId;
    rws_native_baffle::NearestBoundaryBaffle geometry;
    bool visible=true;
    Eigen::Isometry3d selectionTransform=Eigen::Isometry3d::Identity();
    std::string selectionSourcePath;
    double selectionScale=1;
};
struct VirtualBaffleContact { std::string objectId,robotId,link,attachmentId; };
class VirtualBaffleEnvironment {
public:
    static constexpr double widthMetres=10.0,heightMetres=10.0,thicknessMetres=.001;
    static std::vector<rws_native_baffle::VirtualBaffle::Triangle> finiteFaceTriangles(const rws_native_baffle::VirtualBaffle& geometry);
    void build(const simulation_runtime::ProjectSimulationRuntime& runtime);
    bool needsRebuild(const simulation_runtime::ProjectSimulationRuntime& runtime) const;
    // Uses every enabled link collision element and installed tool, independently of detector pair filters.
    bool validState(const simulation_runtime::ProjectSimulationRuntime& runtime,
        double clearance, std::string& reason, std::vector<VirtualBaffleContact>* contacts=nullptr) const;
    const std::vector<WorkpieceBaffle>& baffles() const { return baffles_; }
    nlohmann::json status() const;
    static constexpr const char* extensionKey="rws.virtual_baffles";
private:
    struct Body {
        std::string robotId,link,attachmentId;
        Eigen::Isometry3d local=Eigen::Isometry3d::Identity();
        std::vector<rws_native_baffle::VirtualBaffle::Triangle> triangles;
        Eigen::Vector3d lower=Eigen::Vector3d::Constant(1e300),upper=Eigen::Vector3d::Constant(-1e300);
        double margin=0;
    };
    std::vector<WorkpieceBaffle> baffles_;
    std::vector<Body> bodies_;
    struct SolidRuntime;
    std::shared_ptr<SolidRuntime> solids_;
    std::string error_;
    bool trackSelection_=false;
};
}

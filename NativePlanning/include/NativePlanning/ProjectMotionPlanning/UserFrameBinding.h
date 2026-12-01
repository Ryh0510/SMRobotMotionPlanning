#pragma once
#include <SimulationRuntime/ProjectSimulationRuntime.h>
#include <RobotInstance/RobotInstance.h>
#include <nlohmann/json.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rws_native_planning {
// WORLD fields are a materialized UI/save snapshot. binding.local remains
// relative to the rotating link, so saving at a nonzero angle never rebases it.
struct UserFrameBinding {
    std::string robotId, link;
    Eigen::Isometry3d local = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d world = Eigen::Isometry3d::Identity();
    bool bound() const { return !robotId.empty() && !link.empty(); }

    static Eigen::Isometry3d pose(const nlohmann::json& j) {
        const double x=j.value("x",0.0),y=j.value("y",0.0),z=j.value("z",0.0);
        const double r=j.value("roll",0.0),p=j.value("pitch",0.0),w=j.value("yaw",0.0);
        Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
        t.translation()=Eigen::Vector3d(x,y,z);
        t.linear()=(Eigen::AngleAxisd(w,Eigen::Vector3d::UnitZ())*
            Eigen::AngleAxisd(p,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(r,Eigen::Vector3d::UnitX())).toRotationMatrix();
        if(!t.matrix().allFinite()) throw std::runtime_error("Nonfinite user coordinate frame");
        return t;
    }
    static nlohmann::json jsonPose(const Eigen::Isometry3d& t) {
        const auto& r=t.linear();const double c=std::hypot(r(0,0),r(1,0));
        return {{"x",t.translation().x()},{"y",t.translation().y()},{"z",t.translation().z()},
            {"roll",c>1e-10?std::atan2(r(2,1),r(2,2)):0},
            {"pitch",std::atan2(-r(2,0),c)},
            {"yaw",c>1e-10?std::atan2(r(1,0),r(0,0)):std::atan2(-r(0,1),r(1,1))}};
    }
    static UserFrameBinding read(const simulation_project::ProjectDocument& doc) {
        UserFrameBinding out;
        for(const auto& ext:doc.extensions) if(ext.key=="rws.user_frame") {
            const auto j=nlohmann::json::parse(ext.serializedPayload);
            out.world=pose(j);
            if(j.contains("binding")) {
                const auto& b=j.at("binding");
                out.robotId=b.at("robot_id").get<std::string>();out.link=b.at("link").get<std::string>();
                out.local=pose(b.at("local"));
            }
        }
        return out;
    }
    static UserFrameBinding resolve(const simulation_project::ProjectDocument& doc,
        const simulation_runtime::ProjectSimulationRuntime& runtime) {
        auto out=read(doc);
        if(!out.bound()) {
            // A single semantic turntable is safe to bind automatically. Multiple
            // positioners require an explicit persisted binding.
            const simulation_runtime::RuntimeRobot* table=nullptr;
            for(const auto& robot:runtime.robots()) if(robot.instance && robot.model.links.count("turntable_workpiece")) {
                if(table) return out;
                table=&robot;
            }
            if(table) {out.robotId=table->documentId;out.link="turntable_workpiece";out.local.setIdentity();}
        }
        if(out.bound()) {
            const auto* robot=runtime.robot(out.robotId);
            if(!robot || !robot->instance || !robot->model.links.count(out.link))
                throw std::runtime_error("User coordinate frame turntable binding is unavailable");
            out.world=robot->instance->getLinkTransform(out.link)*out.local;
        }
        return out;
    }
    void store(simulation_project::ProjectDocument& doc) const {
        auto j=jsonPose(world);
        if(bound()) j["binding"]={{"robot_id",robotId},{"link",link},{"local",jsonPose(local)}};
        simulation_project::ProjectExtensionDesc ext;ext.key="rws.user_frame";ext.version=1;ext.serializedPayload=j.dump();
        auto it=std::find_if(doc.extensions.begin(),doc.extensions.end(),[](const auto& e){return e.key=="rws.user_frame";});
        if(it==doc.extensions.end())doc.extensions.push_back(ext);else *it=ext;
    }
};
}

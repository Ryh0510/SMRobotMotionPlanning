#pragma once

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace rws_native_planning::detail {
inline constexpr double transitionBSprayDistanceMultiplier = 3.0;

inline bool isTransitionBControl(const nlohmann::json& point)
{
    return point.value("point_type", 0) == 2 &&
        point.value("collision_parent_edge", nlohmann::json()).is_null() &&
        point.value("collision_transition_b", false);
}

inline std::size_t identifyTransitionBControls(nlohmann::json& points)
{
    std::vector<std::size_t> original;
    original.reserve(points.size());
    for(std::size_t index = 0; index < points.size(); ++index) {
        auto& point = points[index];
        if(point.value("collision_parent_edge", nlohmann::json()).is_null()) {
            original.push_back(index);
        } else {
            point.erase("collision_transition_b");
        }
    }

    const auto role = [&](std::size_t index) { return points[original[index]].value("point_type", 0); };
    // A complete run can share its final B with the start of the next run.
    // One or more middle spray points separate the first boundary and A.
    for(std::size_t start = 0; start + 5 < original.size(); ++start) {
        if(role(start) != 2 || role(start + 1) != 1 || role(start + 2) != 0) {
            continue;
        }
        std::size_t transitionA = start + 3;
        while(transitionA < original.size() && role(transitionA) == 0) {
            ++transitionA;
        }
        if(transitionA + 2 < original.size() && role(transitionA) == 2 &&
            role(transitionA + 1) == 1 && role(transitionA + 2) == 2) {
            points[original[start]]["collision_transition_b"] = true;
            points[original[transitionA + 2]]["collision_transition_b"] = true;
            start = transitionA + 1;
        }
    }
    return std::count_if(points.begin(), points.end(), isTransitionBControl);
}

// Resolve the workpiece target and TCP from the same source record for both
// the preview and the collision workflow. A retained target anchors Preserve.
inline void resolveCollisionSprayGeometry(nlohmann::json& points, const nlohmann::json& settings)
{
    using J = nlohmann::json;
    const auto vec = [](const J& a) { return Eigen::Vector3d(a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()); };
    const auto quat = [](const J& a) { return Eigen::Quaterniond(a.at(3).get<double>(), a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()).normalized(); };
    const auto xyz = [](const Eigen::Vector3d& v) { return J::array({v.x(), v.y(), v.z()}); };
    const auto sign=settings.at("axis_z_sign").get<int>();
    if(sign!=1 && sign!=-1)throw std::runtime_error("Spray axis must be +Z or -Z");
    const Eigen::Vector3d axis(0,0,sign);
    const auto kind=settings.value("input_kind",std::string("preserve"));
    if(kind!="preserve" && kind!="tcp" && kind!="surface")
        throw std::runtime_error("Invalid collision spray input kind");
    std::vector<int> boundarySide(points.size(),0);
    if(settings.contains("lower_boundary_distance_mm") || settings.contains("upper_boundary_distance_mm")) {
        std::vector<std::pair<double,std::size_t>> boundaries;
        for(std::size_t i=0;i<points.size();++i) {
            const auto& point=points[i];
            if(point.value("point_type",0)!=1 ||
                (point.contains("collision_parent_edge") && !point.at("collision_parent_edge").is_null())) continue;
            const auto spray=point.value("spray",J::object());
            const Eigen::Vector3d source=spray.contains("source_position_mm")?
                .001*vec(spray.at("source_position_mm")):vec(point.at("position_m"));
            boundaries.emplace_back(source.squaredNorm(),i);
        }
        // Match Agent: sort original boundaries radially in the trajectory frame.
        std::sort(boundaries.begin(),boundaries.end());
        const auto lowerCount=boundaries.size()==1?1:boundaries.size()/2;
        for(std::size_t i=0;i<boundaries.size();++i) boundarySide[boundaries[i].second]=i<lowerCount?-1:1;
    }
    for(std::size_t i=0;i<points.size();++i) {
        auto& point=points[i];
        auto spray=point.value("spray",J::object());
        const bool transition=point.value("point_type",0)==2 || !point.value("spray_enabled",true);
        if(transition) point["point_type"]=2;
        const auto side=boundarySide[i];
        const char* boundaryKey=side<0?"lower_boundary_distance_mm":"upper_boundary_distance_mm";
        const Eigen::Vector3d origin=1000.*vec(point.at("position_m"));
        const auto retainedSurface=point.find("preview_surface_target_m");
        const double retainedDistance=retainedSurface!=point.end() ? (1000.*vec(*retainedSurface)-origin).norm() : 0.;
        const double distance=side && settings.contains(boundaryKey)?settings.at(boundaryKey).get<double>():
            settings.contains("distance_mm")?settings.at("distance_mm").get<double>():
            spray.value("distance_mm",point.value("spray_distance_mm",retainedDistance));
        if(!std::isfinite(distance))throw std::runtime_error("Non-finite spray distance");
        const J rotation=point.at("quaternion_xyzw");
        const Eigen::Vector3d ray=quat(rotation)*axis;
        Eigen::Vector3d target=origin+distance*ray;
        Eigen::Vector3d tcp=origin;
        if(kind=="surface") {
            target=origin;
            if(!transition) tcp=target-distance*ray;
        } else if(kind=="preserve") {
            target=origin;
            if(spray.contains("target_mm") && spray.value("fixed_target",true)) target=vec(spray.at("target_mm"));
            else if(point.contains("surface_target_mm")) target=vec(point.at("surface_target_mm"));
            else if(point.contains("preview_surface_target_m")) target=1000.*vec(point.at("preview_surface_target_m"));
            if(!transition) tcp=target-distance*ray;
        }
        point["position_m"]=xyz(.001*tcp);
        point["quaternion_xyzw"]=rotation;
        point["spray_distance_mm"]=distance;
        if(!transition) point["surface_target_mm"]=xyz(target);
        else point.erase("surface_target_mm");
        spray["target_mm"]=xyz(target);
        spray["fixed_target"]=!transition;
        spray["axis_tool"]=xyz(axis);
        spray["distance_mm"]=spray["source_distance_mm"]=distance;
        spray["source_position_mm"]=xyz(origin);
        spray["source_quaternion_xyzw"]=rotation;
        spray["original_tcp_position_mm"]=xyz(tcp);
        spray["original_tcp_quaternion_xyzw"]=rotation;
        spray["input_kind"]=kind;
        point["spray"]=std::move(spray);
    }
}
}

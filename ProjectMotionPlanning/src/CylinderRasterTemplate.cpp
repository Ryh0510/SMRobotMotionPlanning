#include <ProjectMotionPlanning/CylinderRasterTemplate.h>

#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace motion_planning {
CylinderRasterPath makeCylinderRaster(const motion_planning::CoordinatedIkModel& model,
    const CylinderRasterSettings& settings)
{
    constexpr double pi = 3.14159265358979323846;
    if(!model.forward || model.seed.size()!=model.armJointCount+1 || model.bounds.size()!=model.seed.size())
        throw std::invalid_argument("Cylinder raster requires an arm and a single-axis turntable.");
    for(double v : {settings.radius,settings.height,settings.clearance,settings.speed})
        if(!std::isfinite(v) || v<=0) throw std::invalid_argument("Cylinder dimensions, clearance and speed must be positive.");
    if(!std::isfinite(settings.bottom) || settings.bottom<0 || settings.columns<3 || settings.columns>180 ||
        settings.radius>1 || settings.height>2 || settings.clearance>1 || settings.speed>1)
        throw std::invalid_argument("Cylinder raster parameters are outside the supported range.");
    const auto frames=model.forward(model.seed);
    auto shifted=model.seed; shifted.back()+=1e-4;
    const Eigen::Isometry3d delta=frames.worldWorkpiece.inverse()*model.forward(shifted).worldWorkpiece;
    if(delta.translation().norm()>1e-7 ||
        !delta.linear().isApprox(Eigen::AngleAxisd(1e-4,Eigen::Vector3d::UnitZ()).toRotationMatrix(),1e-7))
        throw std::invalid_argument("The workpiece origin must lie on the turntable local +Z rotation axis.");
    const double start=model.seed.back();
    const auto& bound=model.bounds.back();
    double direction=0;
    if(start-2*pi>=bound.lower-1e-10) direction=-1;
    else if(start+2*pi<=bound.upper+1e-10) direction=1;
    else throw std::invalid_argument("The turntable needs a full revolution of remaining travel.");
    const Eigen::Vector3d relative=(frames.worldWorkpiece.inverse()*frames.worldTcp).translation();
    const double firstAngle=std::atan2(relative.y(),relative.x());
    CylinderRasterPath out; out.settings=settings;
    out.source.id="cylinder_raster"; out.source.name="Cylinder side raster";
    out.source.robotId=model.robotId;
    out.source.processMetadata=nlohmann::json{{"template","cylinder_vertical_raster"},
        {"frame","workpiece"},{"radius_m",settings.radius},{"height_m",settings.height},
        {"bottom_m",settings.bottom},{"clearance_m",settings.clearance},{"columns",settings.columns},
        {"tcp_axis","+z"},{"speed_m_s",settings.speed}}.dump();
    out.options.targetFrame=motion_planning::CoordinatedTargetFrame::Workpiece;
    out.options.externalPolicy=motion_planning::ExternalAxisPolicy::Prescribed;
    // Pick a tool roll close to the live TCP while making tool +Z point inward.
    const Eigen::Matrix3d initial=frames.worldWorkpiece.linear().transpose()*frames.worldTcp.linear();
    const Eigen::Vector3d z(-std::cos(firstAngle),-std::sin(firstAngle),0);
    Eigen::Vector3d x=initial.col(0)-z*z.dot(initial.col(0));
    if(x.norm()<.1) x=Eigen::Vector3d::UnitZ();
    x.normalize();
    Eigen::Matrix3d first; first.col(0)=x; first.col(1)=z.cross(x); first.col(2)=z;
    double stamp=0;
    auto append=[&](double sweep,double height) {
        const double angle=firstAngle-direction*sweep;
        robottrajectory::TimedCartesianPoint point;
        point.tcpPose.translation()=Eigen::Vector3d((settings.radius+settings.clearance)*std::cos(angle),
            (settings.radius+settings.clearance)*std::sin(angle),height);
        point.tcpPose.linear()=Eigen::AngleAxisd(-direction*sweep,Eigen::Vector3d::UnitZ()).toRotationMatrix()*first;
        const auto& points=out.source.cartesianControlPoints.points;
        if(!points.empty()) {
            const double distance=(point.tcpPose.translation()-points.back().tcpPose.translation()).norm();
            const double rotation=Eigen::AngleAxisd(point.tcpPose.linear()*points.back().tcpPose.linear().transpose()).angle();
            stamp+=std::max({distance/settings.speed,rotation/.15,.001});
        }
        point.time=stamp;
        out.source.cartesianControlPoints.points.push_back(point);
        // Clamp round-off at physical endpoints, preserving actual turns.
        out.options.externalPositions.push_back({std::clamp(start+direction*sweep,bound.lower,bound.upper)});
    };
    const int vertical=std::max(1,int(std::ceil(settings.height/.003)));
    const int around=std::max(1,int(std::ceil(2*pi/settings.columns/.02)));
    append(0,settings.bottom);
    // Include the closing meridian so a complete 360-degree side is covered.
    for(int column=0;column<=settings.columns;++column) {
        const double sweep=2*pi*column/settings.columns;
        const bool up=column%2==0;
        for(int k=1;k<=vertical;++k)
            append(sweep,settings.bottom+settings.height*(up?double(k)/vertical:1.-double(k)/vertical));
        if(column<settings.columns) for(int k=1;k<=around;++k)
            append(sweep+2*pi/settings.columns*double(k)/around,settings.bottom+(up?settings.height:0));
    }
    return out;
}
}

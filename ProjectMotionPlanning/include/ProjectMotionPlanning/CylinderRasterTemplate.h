#pragma once

#include <ProjectMotionPlanning/CoordinatedInverseKinematics.h>

namespace motion_planning {

struct CylinderRasterSettings {
    double radius = .05;
    double height = .12;
    double bottom = .02;
    double clearance = .03;
    int columns = 12;
    double speed = .025;
};

struct CylinderRasterPath {
    motion_planning::StoredMotionPlan source;
    motion_planning::CoordinatedIkOptions options;
    CylinderRasterSettings settings;
};

// Side measurement raster in the workpiece frame. +Z of TCP points at the surface.
// A prescribed unwrapped table curve keeps the measured side near the arm.
CylinderRasterPath makeCylinderRaster(const motion_planning::CoordinatedIkModel& model,
    const CylinderRasterSettings& settings = {});

}

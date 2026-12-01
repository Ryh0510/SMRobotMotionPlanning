#pragma once

#include <NativePlanning/ProjectMotionPlanning/CoordinatedInverseKinematics.h>

namespace rws_native_program {

struct CylinderRasterSettings {
    double radius = .05;
    double height = .12;
    double bottom = .02;
    double clearance = .03;
    int columns = 12;
    double speed = .025;
};

struct CylinderRasterPath {
    rws_native_planning::StoredMotionPlan source;
    rws_native_planning::CoordinatedIkOptions options;
    CylinderRasterSettings settings;
};

// Side measurement raster in the workpiece frame. +Z of TCP points at the surface.
// A prescribed unwrapped table curve keeps the measured side near the arm.
CylinderRasterPath makeCylinderRaster(const rws_native_planning::CoordinatedIkModel& model,
    const CylinderRasterSettings& settings = {});

}

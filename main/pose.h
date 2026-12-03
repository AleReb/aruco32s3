#pragma once

#include "apriltag.h"

typedef struct {
    double fx, fy, cx, cy;
    double k1, k2, p1, p2, k3;
} pose_intrinsics_t;

typedef struct {
    double xyz[3];
    double rms_px;
    double second_rms_px;
} marker_pose_t;

bool marker_pose(const apriltag_detection_t *detection,
                 const pose_intrinsics_t *camera, double side_mm, bool refine,
                 marker_pose_t *result);

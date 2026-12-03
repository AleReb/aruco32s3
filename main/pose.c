#include "pose.h"

#include <math.h>
#include "apriltag_pose.h"
#include "common/homography.h"

// Same corner order as estimate_tag_pose_orthogonal_iteration().
static const double corners[4][2] = {{-1, 1}, {1, 1}, {1, -1}, {-1, -1}};

static void distort(const pose_intrinsics_t *camera, double x, double y,
                    double *xd, double *yd)
{
    double r2 = x*x + y*y;
    double radial = 1 + r2*(camera->k1 + r2*(camera->k2 + r2*camera->k3));
    *xd = x*radial + 2*camera->p1*x*y + camera->p2*(r2 + 2*x*x);
    *yd = y*radial + camera->p1*(r2 + 2*y*y) + 2*camera->p2*x*y;
}

static bool correct_corner(const pose_intrinsics_t *camera, const double pixel[2],
                           double corrected[2])
{
    double xd = (pixel[0] - camera->cx) / camera->fx;
    double yd = (pixel[1] - camera->cy) / camera->fy;
    double x = xd;
    double y = yd;

    for (int iteration = 0; iteration < 30; ++iteration) {
        double predicted_x, predicted_y;
        distort(camera, x, y, &predicted_x, &predicted_y);
        double dx = xd - predicted_x;
        double dy = yd - predicted_y;
        if (hypot(camera->fx*dx, camera->fy*dy) < 0.01) {
            corrected[0] = camera->fx*x + camera->cx;
            corrected[1] = camera->fy*y + camera->cy;
            return true;
        }
        x += dx;
        y += dy;
    }
    return false;
}

static double reprojection_rms(const pose_intrinsics_t *camera,
                               const apriltag_detection_t *detection,
                               const apriltag_pose_t *pose, double half_side)
{
    if (!pose->R || !pose->t) {
        return INFINITY;
    }

    double sum = 0;
    for (int i = 0; i < 4; ++i) {
        double position[3];
        for (int axis = 0; axis < 3; ++axis) {
            position[axis] = MATD_EL(pose->t, axis, 0) +
                half_side*(MATD_EL(pose->R, axis, 0)*corners[i][0] +
                           MATD_EL(pose->R, axis, 1)*corners[i][1]);
        }
        if (!isfinite(position[2]) || position[2] <= 0) {
            return INFINITY;
        }

        double x, y;
        distort(camera, position[0]/position[2], position[1]/position[2], &x, &y);
        double du = camera->fx*x + camera->cx - detection->p[i][0];
        double dv = camera->fy*y + camera->cy - detection->p[i][1];
        sum += du*du + dv*dv;
    }
    return isfinite(sum) ? sqrt(sum / 4) : INFINITY;
}

bool marker_pose(const apriltag_detection_t *detection,
                 const pose_intrinsics_t *camera, double side_mm, bool refine,
                 marker_pose_t *result)
{
    apriltag_detection_t corrected = *detection;
    bool has_distortion = camera->k1 || camera->k2 || camera->p1 ||
                          camera->p2 || camera->k3;
    if (has_distortion) {
        zarray_t *pairs = zarray_create(sizeof(float[4]));
        for (int i = 0; i < 4; ++i) {
            if (!correct_corner(camera, detection->p[i], corrected.p[i])) {
                zarray_destroy(pairs);
                return false;
            }
            float pair[4] = {corners[i][0], corners[i][1],
                             corrected.p[i][0], corrected.p[i][1]};
            zarray_add(pairs, pair);
        }
        corrected.H = homography_compute(pairs, HOMOGRAPHY_COMPUTE_FLAG_SVD);
        zarray_destroy(pairs);
        if (!corrected.H) {
            return false;
        }
    }

    apriltag_detection_info_t info = {
        .det = &corrected, .tagsize = side_mm,
        .fx = camera->fx, .fy = camera->fy, .cx = camera->cx, .cy = camera->cy,
    };
    apriltag_pose_t poses[2] = {0};
    if (refine) {
        double error1, error2;
        estimate_tag_pose_orthogonal_iteration(&info, &error1, &poses[0],
                                              &error2, &poses[1], 50);
    } else {
        estimate_pose_for_tag_homography(&info, &poses[0]);
    }
    if (has_distortion) {
        matd_destroy(corrected.H);
    }

    double rms[2] = {
        reprojection_rms(camera, detection, &poses[0], side_mm/2),
        reprojection_rms(camera, detection, &poses[1], side_mm/2),
    };
    int best = rms[0] <= rms[1] ? 0 : 1;
    bool valid = isfinite(rms[best]);
    if (valid) {
        for (int axis = 0; axis < 3; ++axis) {
            result->xyz[axis] = MATD_EL(poses[best].t, axis, 0);
        }
        result->rms_px = rms[best];
        result->second_rms_px = rms[1 - best];
    }
    for (int i = 0; i < 2; ++i) {
        if (poses[i].R) {
            matd_destroy(poses[i].R);
            matd_destroy(poses[i].t);
        }
    }
    return valid;
}

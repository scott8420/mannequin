#pragma once
#include "core/Math.hpp"

// Camera -- an orbit camera that speaks in lenses: focal length in mm on a
// 35 mm frame (24 mm tall), so 24 mm is wide and close, 135 mm long and flat.
// The renderer and (M4) saved shots and presets are built on it.
namespace mannequin {

constexpr double kSensorHeightMm = 24.0;
constexpr double kMinFocalMm = 18.0, kMaxFocalMm = 200.0;

double vertical_fov(double focal_mm);  // radians

struct Ray {
    Vec3 origin, dir;  // dir is unit length
};

struct Camera {
    Vec3 target{0, 1.0, 0};  // the point orbited around
    double distance = 4.0;   // metres from target to eye
    double yaw_deg = 0;      // 0: in front of the figure (+z), looking back at it; positive turns toward its left
    double pitch_deg = 0;    // positive: above, looking down
    double roll_deg = 0;     // Dutch tilt
    double focal_mm = 50;

    Vec3 eye() const;
    Vec3 forward() const;    // unit, eye -> target
    Vec3 right() const;      // unit, screen right (with roll)
    Vec3 up() const;         // unit, screen up (with roll)

    Mat4 view() const;
    Mat4 projection(double aspect, double near_m = 0.05, double far_m = 200.0) const;

    void orbit(double dyaw_deg, double dpitch_deg);  // pitch stays within +-89
    void pan(double right_m, double up_m);           // moves eye and target together
    void dolly(double factor);                       // distance *= factor, kept within 0.2 .. 100 m
    // Change lens. With keep_subject_size the camera moves so the target plane
    // keeps its size on screen (a dolly zoom): only the perspective changes.
    void set_focal(double mm, bool keep_subject_size = false);
    // Screen <-> world. NDC runs -1..1, y up; z is depth (-1 near .. 1 far).
    Vec3 project(double aspect, const Vec3& world) const;
    Ray ray(double aspect, double ndc_x, double ndc_y) const;

    // Aim at the middle of a box and back off until its height fills `fill` of the frame.
    void frame(const Vec3& lo, const Vec3& hi, double aspect, double fill = 0.85);
};

}  // namespace mannequin

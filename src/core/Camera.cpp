#include "core/Camera.hpp"

#include <algorithm>

namespace mannequin {

double vertical_fov(double focal_mm) { return 2.0 * std::atan(0.5 * kSensorHeightMm / focal_mm); }

Vec3 Camera::eye() const {
    const double y = deg2rad(yaw_deg), p = deg2rad(pitch_deg);
    return target + Vec3{std::cos(p) * std::sin(y), std::sin(p), std::cos(p) * std::cos(y)} * distance;
}

Vec3 Camera::forward() const { return normalize(target - eye()); }

Vec3 Camera::right() const {
    const Vec3 f = forward();
    const Vec3 r = normalize(cross(f, {0, 1, 0}));
    return Quat::axis_angle(f, -deg2rad(roll_deg)).rotate(r);
}

Vec3 Camera::up() const { return cross(right(), forward()); }

Mat4 Camera::view() const {
    const Vec3 f = forward(), r = right(), u = up(), e = eye();
    Mat4 m;
    const double c[16] = {r.x, u.x, -f.x, 0, r.y, u.y, -f.y, 0, r.z, u.z, -f.z, 0,
                          -dot(r, e), -dot(u, e), dot(f, e), 1};
    for (int i = 0; i < 16; ++i) m.m[i] = static_cast<float>(c[i]);
    return m;
}

Mat4 Camera::projection(double aspect, double n, double f) const {
    const double t = 1.0 / std::tan(vertical_fov(focal_mm) / 2);
    Mat4 m;
    for (float& v : m.m) v = 0;
    m.m[0] = static_cast<float>(t / aspect);
    m.m[5] = static_cast<float>(t);
    m.m[10] = static_cast<float>((f + n) / (n - f));
    m.m[11] = -1;
    m.m[14] = static_cast<float>(2 * f * n / (n - f));
    return m;
}

void Camera::orbit(double dyaw, double dpitch) {
    yaw_deg = std::remainder(yaw_deg + dyaw, 360.0);
    pitch_deg = std::clamp(pitch_deg + dpitch, -89.0, 89.0);
}

void Camera::pan(double r, double u) { target = target + right() * r + up() * u; }

void Camera::dolly(double factor) { distance = std::clamp(distance * factor, 0.2, 100.0); }

void Camera::set_focal(double mm, bool keep) {
    mm = std::clamp(mm, kMinFocalMm, kMaxFocalMm);
    if (keep) {
        // Visible height at the target is 2 d tan(fov/2) = d * sensor / focal.
        distance = std::clamp(distance * mm / focal_mm, 0.2, 100.0);
    }
    focal_mm = mm;
}

void Camera::frame(const Vec3& lo, const Vec3& hi, double aspect, double fill) {
    target = (lo + hi) * 0.5;
    const double h = std::max(hi.y - lo.y, 1e-3), w = std::max(std::max(hi.x - lo.x, hi.z - lo.z), 1e-3);
    const double need = std::max(h, w / std::max(aspect, 1e-3)) / fill;  // visible height wanted
    const double half = std::tan(vertical_fov(focal_mm) / 2);
    distance = std::clamp(need / (2 * half) + 0.5 * std::max(hi.z - lo.z, 0.0), 0.2, 100.0);
}

}  // namespace mannequin

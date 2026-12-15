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
    Mat4 m;
    if (ortho()) {
        const double hh = ortho_height / 2, hw = hh * aspect;
        for (float& v : m.m) v = 0;
        m.m[0] = static_cast<float>(1 / hw);
        m.m[5] = static_cast<float>(1 / hh);
        m.m[10] = static_cast<float>(-2 / (f - n));
        m.m[14] = static_cast<float>(-(f + n) / (f - n));
        m.m[15] = 1;
        return m;
    }
    const double t = 1.0 / std::tan(vertical_fov(focal_mm) / 2);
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

void Camera::dolly(double factor) {
    if (ortho()) ortho_height = std::clamp(ortho_height * factor, 0.05, 200.0);
    else distance = std::clamp(distance * factor, 0.2, 100.0);
}

double Camera::metres_per_pixel(const Vec3& world, int pixels_tall) const {
    const double px = std::max(1, pixels_tall);
    if (ortho()) return ortho_height / px;
    const double depth = std::max(0.05, dot(world - eye(), forward()));
    return depth * kSensorHeightMm / focal_mm / px;
}

void Camera::fit(const std::vector<Vec3>& pts, double aspect, double fill, double max_x, double max_y) {
    if (pts.empty()) return;
    Vec3 lo = pts[0], hi = pts[0];
    for (const Vec3& p : pts) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    target = (lo + hi) * 0.5;
    const double size = std::max(length(hi - lo), 0.01);
    if (ortho()) distance = std::max(distance, size + 2.0);  // in front of everything
    // A few passes: fit, then centre what is seen (a box's middle isn't the middle of its image).
    for (int pass = 0; pass < 3; ++pass) {
        // The view-projection is built once per call, not once per point:
        // the figure has thousands of vertices and this runs ~180 times.
        auto extent = [&](double& x0, double& x1, double& y0, double& y1) {
            x0 = y0 = 1e9; x1 = y1 = -1e9;
            const Mat4 vp = projection(aspect) * view();
            const float* m = vp.m;
            for (const Vec3& p : pts) {
                const double w = m[3] * p.x + m[7] * p.y + m[11] * p.z + m[15];
                const double nx = (m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12]) / w;
                const double ny = (m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13]) / w;
                x0 = std::min(x0, nx); x1 = std::max(x1, nx); y0 = std::min(y0, ny); y1 = std::max(y1, ny);
            }
        };
        double x0, x1, y0, y1;
        if (ortho()) {
            ortho_height = size;
            extent(x0, x1, y0, y1);
            ortho_height *= std::max((x1 - x0) / 2 / max_x, (y1 - y0) / 2 / max_y) / fill;
        } else {
            // Binary search the distance: further away, smaller image.
            double a = 0.05, b = 200;
            for (int i = 0; i < 60; ++i) {
                distance = 0.5 * (a + b);
                bool behind = false;
                const Vec3 e = eye(), f = forward();
                for (const Vec3& p : pts) behind = behind || dot(p - e, f) < 0.02;
                extent(x0, x1, y0, y1);
                const double m = std::max(std::max(std::fabs(x0), std::fabs(x1)) / max_x,
                                          std::max(std::fabs(y0), std::fabs(y1)) / max_y);
                if (behind || m > fill) a = distance; else b = distance;
            }
            distance = b;
        }
        extent(x0, x1, y0, y1);
        // Pan so the image is centred.
        const double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
        const double half_h = ortho() ? ortho_height / 2 : distance * std::tan(vertical_fov(focal_mm) / 2);
        pan(cx * half_h * aspect, cy * half_h);
    }
}

void Camera::set_focal(double mm, bool keep) {
    mm = std::clamp(mm, kMinFocalMm, kMaxFocalMm);
    if (keep) {
        // Visible height at the target is 2 d tan(fov/2) = d * sensor / focal.
        distance = std::clamp(distance * mm / focal_mm, 0.2, 100.0);
    }
    focal_mm = mm;
}

Vec3 Camera::project(double aspect, const Vec3& p) const {
    const Mat4 vp = projection(aspect) * view();
    const float* a = vp.m;
    const double x = a[0] * p.x + a[4] * p.y + a[8] * p.z + a[12], y = a[1] * p.x + a[5] * p.y + a[9] * p.z + a[13],
                 z = a[2] * p.x + a[6] * p.y + a[10] * p.z + a[14], w = a[3] * p.x + a[7] * p.y + a[11] * p.z + a[15];
    return {x / w, y / w, z / w};
}

Ray Camera::ray(double aspect, double nx, double ny) const {
    if (ortho()) {
        const double hh = ortho_height / 2;
        return {eye() + right() * (nx * hh * aspect) + up() * (ny * hh), forward()};
    }
    const double t = std::tan(vertical_fov(focal_mm) / 2);
    const Vec3 d = forward() + right() * (nx * t * aspect) + up() * (ny * t);
    return {eye(), normalize(d)};
}

void Camera::frame(const Vec3& lo, const Vec3& hi, double aspect, double fill) {
    target = (lo + hi) * 0.5;
    const double h = std::max(hi.y - lo.y, 1e-3), w = std::max(std::max(hi.x - lo.x, hi.z - lo.z), 1e-3);
    const double need = std::max(h, w / std::max(aspect, 1e-3)) / fill;  // visible height wanted
    const double half = std::tan(vertical_fov(focal_mm) / 2);
    distance = std::clamp(need / (2 * half) + 0.5 * std::max(hi.z - lo.z, 0.0), 0.2, 100.0);
}

}  // namespace mannequin

#pragma once
#include <cmath>

// Small hand-written math, on purpose: three types and the handful of
// operations the rig and the viewport need. No external math library.
namespace mannequin {

struct Vec3 {
    double x = 0, y = 0, z = 0;

    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    constexpr bool operator==(const Vec3&) const = default;
};
constexpr Vec3 operator*(double s, const Vec3& v) { return v * s; }

constexpr double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(const Vec3& v) { return std::sqrt(dot(v, v)); }
inline Vec3 normalize(const Vec3& v) {
    const double l = length(v);
    return l > 0 ? v * (1.0 / l) : Vec3{};
}

// Unit quaternion, w + xi + yj + zk. Rotations of joints are stored as these
// (no gimbal lock); Euler angles exist only at the limits and in the UI.
struct Quat {
    double w = 1, x = 0, y = 0, z = 0;

    static Quat axis_angle(const Vec3& axis, double radians) {
        const Vec3 a = normalize(axis);
        const double s = std::sin(radians * 0.5);
        return {std::cos(radians * 0.5), a.x * s, a.y * s, a.z * s};
    }
    constexpr Quat operator*(const Quat& o) const {
        return {w * o.w - x * o.x - y * o.y - z * o.z,
                w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x,
                w * o.z + x * o.y - y * o.x + z * o.w};
    }
    constexpr Quat conjugate() const { return {w, -x, -y, -z}; }
    constexpr bool operator==(const Quat&) const = default;
    Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = cross(u, v) * 2.0;
        return v + t * w + cross(u, t);
    }
    Quat normalized() const {
        const double l = std::sqrt(w * w + x * x + y * y + z * z);
        return l > 0 ? Quat{w / l, x / l, y / l, z / l} : Quat{};
    }
    // The shortest rotation taking direction a onto direction b.
    static Quat from_to(const Vec3& a, const Vec3& b) {
        const Vec3 u = normalize(a), v = normalize(b);
        const double d = dot(u, v);
        if (d < -1.0 + 1e-12) {  // opposite: any axis perpendicular to u
            Vec3 axis = cross(u, Vec3{1, 0, 0});
            if (length(axis) < 1e-6) axis = cross(u, Vec3{0, 1, 0});
            return axis_angle(axis, 3.14159265358979323846);
        }
        const Vec3 c = cross(u, v);
        return Quat{1.0 + d, c.x, c.y, c.z}.normalized();
    }
};

// Angle between two rotations, in radians (0 .. pi).
inline double angle_between(const Quat& a, const Quat& b) {
    const Quat d = a.conjugate() * b;  // atan2 keeps precision near zero, where acos loses it
    return 2.0 * std::atan2(std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z), std::fabs(d.w));
}

// Column-major 4x4, the layout GL expects.
struct Mat4 {
    float m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

    // Rotation r, then translation t.
    static Mat4 rigid(const Quat& r, const Vec3& t) {
        const Vec3 cx = r.rotate({1, 0, 0}), cy = r.rotate({0, 1, 0}), cz = r.rotate({0, 0, 1});
        Mat4 a;
        const double c[16] = {cx.x, cx.y, cx.z, 0, cy.x, cy.y, cy.z, 0, cz.x, cz.y, cz.z, 0, t.x, t.y, t.z, 1};
        for (int i = 0; i < 16; ++i) a.m[i] = static_cast<float>(c[i]);
        return a;
    }
    Mat4 operator*(const Mat4& o) const {
        Mat4 r;
        for (int c = 0; c < 4; ++c)
            for (int row = 0; row < 4; ++row) {
                float s = 0;
                for (int k = 0; k < 4; ++k) s += m[k * 4 + row] * o.m[c * 4 + k];
                r.m[c * 4 + row] = s;
            }
        return r;
    }
    Vec3 transform_point(const Vec3& p) const {
        return {m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12],
                m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
                m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
    }
};

constexpr double kPi = 3.14159265358979323846;
constexpr double deg2rad(double d) { return d * kPi / 180.0; }
constexpr double rad2deg(double r) { return r * 180.0 / kPi; }

}  // namespace mannequin

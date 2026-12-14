#include "core/Pose.hpp"

#include <algorithm>
#include <string>

namespace mannequin {

WorldPose forward_kinematics(const Skeleton& s, const Pose& p) {
    WorldPose w;
    for (int i = 0; i < kJointCount; ++i) {
        const Joint& j = s.joints[i];
        if (j.parent < 0) {
            w.position[i] = j.offset + p.root_offset;
            w.rotation[i] = p.rotation[i].normalized();
        } else {
            const Quat& pr = w.rotation[j.parent];
            w.position[i] = w.position[j.parent] + pr.rotate(j.offset);
            w.rotation[i] = (pr * p.rotation[i]).normalized();
        }
    }
    return w;
}

std::array<Mat4, kJointCount> skinning_matrices(const Skeleton& s, const WorldPose& w) {
    std::array<Mat4, kJointCount> m;
    for (int i = 0; i < kJointCount; ++i) {
        // Undo the rest position, rotate, move to the posed position.
        const Vec3 rest = s.rest_world(static_cast<J>(i));
        m[i] = Mat4::rigid(w.rotation[i], w.position[i] - w.rotation[i].rotate(rest));
    }
    return m;
}

// ── Limits ──────────────────────────────────────────────────────────────────

Vec3 to_angles(const Quat& qin) {
    Quat q = qin.normalized();
    if (q.w < 0) q = {-q.w, -q.x, -q.y, -q.z};

    // Twist: q projected onto rotations about y.
    Quat twist{q.w, 0, q.y, 0};
    const double tl = std::sqrt(twist.w * twist.w + twist.y * twist.y);
    twist = tl > 1e-9 ? Quat{twist.w / tl, 0, twist.y / tl, 0} : Quat{};  // a 180-degree swing: no twist
    double tw = 2.0 * std::atan2(twist.y, twist.w);
    if (tw > kPi) tw -= 2 * kPi;
    if (tw < -kPi) tw += 2 * kPi;

    Quat swing = q * twist.conjugate();
    if (swing.w < 0) swing = {-swing.w, -swing.x, -swing.y, -swing.z};
    const double half = std::acos(std::clamp(swing.w, -1.0, 1.0));
    const double sh = std::sin(half);
    const double k = sh > 1e-9 ? 2.0 * half / sh : 2.0;  // rotation vector = axis * angle
    return {rad2deg(swing.x * k), rad2deg(tw), rad2deg(swing.z * k)};
}

Quat from_angles(const Vec3& d) {
    const Quat twist = Quat::axis_angle({0, 1, 0}, deg2rad(d.y));
    const Vec3 sv{deg2rad(d.x), 0, deg2rad(d.z)};
    const double a = length(sv);
    const Quat swing = a > 1e-12 ? Quat::axis_angle(sv, a) : Quat{};
    return swing * twist;
}

Quat clamp_to_limits(const Joint& j, const Quat& q) {
    Vec3 a = to_angles(q);
    a.x = std::clamp(a.x, j.limits.min.x, j.limits.max.x);
    a.y = std::clamp(a.y, j.limits.min.y, j.limits.max.y);
    a.z = std::clamp(a.z, j.limits.min.z, j.limits.max.z);
    const double sw = std::hypot(a.x, a.z);
    if (sw > 180.0) { a.x *= 180.0 / sw; a.z *= 180.0 / sw; }
    return from_angles(a);
}

bool within_limits(const Joint& j, const Quat& q, double tol) {
    const Vec3 a = to_angles(q);
    return a.x >= j.limits.min.x - tol && a.x <= j.limits.max.x + tol &&
           a.y >= j.limits.min.y - tol && a.y <= j.limits.max.y + tol &&
           a.z >= j.limits.min.z - tol && a.z <= j.limits.max.z + tol;
}

void clamp_pose(const Skeleton& s, Pose& p) {
    for (int i = 0; i < kJointCount; ++i)
        if (s.joints[i].parent >= 0) p.rotation[i] = clamp_to_limits(s.joints[i], p.rotation[i]);
}

// ── Names, mirroring ────────────────────────────────────────────────────────

int find_joint(const Skeleton& s, std::string_view name) {
    for (int i = 0; i < kJointCount; ++i)
        if (s.joints[i].name == name) return i;
    return -1;
}

int mirror_joint(const Skeleton& s, int i) {
    const std::string_view n = s.joints[i].name;
    if (n.size() < 2 || n[n.size() - 2] != '.') return i;
    const char side = n.back();
    if (side != 'L' && side != 'R') return i;
    std::string other(n);
    other.back() = side == 'L' ? 'R' : 'L';
    const int m = find_joint(s, other);
    return m < 0 ? i : m;
}

Quat mirror_rotation(const Quat& q) {
    // Reflecting through x = 0 keeps the x part of the axis (a pseudo-vector)
    // and flips y and z.
    return {q.w, q.x, -q.y, -q.z};
}

Pose mirrored(const Skeleton& s, const Pose& p) {
    Pose out;
    out.root_offset = {-p.root_offset.x, p.root_offset.y, p.root_offset.z};
    for (int i = 0; i < kJointCount; ++i) out.rotation[mirror_joint(s, i)] = mirror_rotation(p.rotation[i]);
    return out;
}

void copy_side(const Skeleton& s, Pose& p, Side from) {
    const char suffix = from == Side::Left ? 'L' : 'R';
    for (int i = 0; i < kJointCount; ++i) {
        const std::string_view n = s.joints[i].name;
        if (n.size() >= 2 && n[n.size() - 2] == '.' && n.back() == suffix)
            p.rotation[mirror_joint(s, i)] = mirror_rotation(p.rotation[i]);
    }
}

}  // namespace mannequin

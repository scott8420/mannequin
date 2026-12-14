#include "core/IK.hpp"

#include <algorithm>

namespace mannequin {

LimbJoints limb_joints(Limb limb) {
    switch (limb) {
    case Limb::ArmL: return {J::ShoulderL, J::ElbowL, J::WristL};
    case Limb::ArmR: return {J::ShoulderR, J::ElbowR, J::WristR};
    case Limb::LegL: return {J::HipL, J::KneeL, J::AnkleL};
    case Limb::LegR: return {J::HipR, J::KneeR, J::AnkleR};
    }
    return {J::ShoulderL, J::ElbowL, J::WristL};
}

Vec3 default_pole(const Skeleton& s, const WorldPose& w, Limb limb) {
    const LimbJoints lj = limb_joints(limb);
    const int root = static_cast<int>(lj.root);
    const Quat& frame = w.rotation[s.joints[root].parent];
    const bool arm = limb == Limb::ArmL || limb == Limb::ArmR;
    const bool left = limb == Limb::ArmL || limb == Limb::LegL;
    // Elbows point back and a little out; knees point forward.
    const Vec3 local = arm ? Vec3{left ? 0.3 : -0.3, 0, -1} : Vec3{0, 0, 1};
    const double reach = length(s[lj.mid].offset) + length(s[lj.end].offset);
    return w.pos(lj.mid) + frame.rotate(normalize(local)) * reach;
}

IkResult solve_two_bone(const Skeleton& s, Pose& p, Limb limb, const Vec3& target, const Vec3& pole,
                        const Quat* end_world) {
    const LimbJoints lj = limb_joints(limb);
    const Joint& root = s[lj.root];
    const Joint& mid = s[lj.mid];
    const Joint& end = s[lj.end];

    const WorldPose before = forward_kinematics(s, p);
    const Quat end_rot = end_world ? *end_world : before.rot(lj.end);
    const Vec3 a = before.pos(lj.root);
    const Quat parent_rot = before.rotation[root.parent];

    // The rest limb is straight (the skeleton builds it so; the selftest
    // checks it), so the hinge angle is the outside angle of the triangle.
    const Vec3 u = mid.offset, v = end.offset;
    const double l1 = length(u), l2 = length(v);
    const Vec3 dv = target - a;
    const double d = length(dv);
    const double dc = std::clamp(d, std::fabs(l1 - l2) + 1e-9, (l1 + l2) * (1 - 1e-12));
    const double cos_inner = std::clamp((l1 * l1 + l2 * l2 - dc * dc) / (2 * l1 * l2), -1.0, 1.0);
    const double bend = kPi - std::acos(cos_inner);
    // Elbows bend about -x, knees about +x: whichever side the limits allow.
    double theta = mid.limits.max.x > 0 ? bend : -bend;
    theta = std::clamp(theta, deg2rad(mid.limits.min.x), deg2rad(mid.limits.max.x));
    const Quat q_mid = Quat::axis_angle({1, 0, 0}, theta);

    // Turn the bent limb so it points at the target...
    const Vec3 v_root = u + q_mid.rotate(v);  // root -> end, in the root's frame
    Vec3 dir = d > 1e-9 ? dv * (1.0 / d) : before.rot(lj.root).rotate(normalize(v_root));
    Quat w_root = Quat::from_to(v_root, dir);
    // ...then roll it about that line so the mid joint faces the pole.
    const Vec3 e = w_root.rotate(u);
    const Vec3 ep = e - dir * dot(e, dir);
    const Vec3 pp = (pole - a) - dir * dot(pole - a, dir);
    if (length(ep) > 1e-9 && length(pp) > 1e-9) {
        const double phi = std::atan2(dot(cross(ep, pp), dir), dot(ep, pp));
        w_root = Quat::axis_angle(dir, phi) * w_root;
    }

    p[lj.root] = clamp_to_limits(root, parent_rot.conjugate() * w_root);
    p[lj.mid] = clamp_to_limits(mid, q_mid);
    const WorldPose bent = forward_kinematics(s, p);
    p[lj.end] = clamp_to_limits(end, bent.rot(lj.mid).conjugate() * end_rot);

    const WorldPose after = forward_kinematics(s, p);
    IkResult r;
    r.error = length(after.pos(lj.end) - target);
    r.reached = r.error < 1e-4;
    return r;
}

Pin capture_pin(const WorldPose& w, Limb limb) {
    const J end = limb_joints(limb).end;
    return {limb, w.pos(end), w.rot(end)};
}

IkResult apply_pin(const Skeleton& s, Pose& p, const Pin& pin) {
    const WorldPose w = forward_kinematics(s, p);
    return solve_two_bone(s, p, pin.limb, pin.position, default_pole(s, w, pin.limb), &pin.rotation);
}

void keep_feet_planted(const Skeleton& s, Pose& p, const Pose& before) {
    const WorldPose w = forward_kinematics(s, before);
    const Pin left = capture_pin(w, Limb::LegL), right = capture_pin(w, Limb::LegR);
    apply_pin(s, p, left);
    apply_pin(s, p, right);
}

}  // namespace mannequin

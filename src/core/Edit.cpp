#include "core/Edit.hpp"

#include <algorithm>
#include <limits>

namespace mannequin {
namespace {

std::vector<Vec3> skinned_positions(const Skeleton& s, const Mesh& m, const Pose& p) {
    const auto skin = skinning_matrices(s, forward_kinematics(s, p));
    std::vector<Vec3> out;
    out.reserve(m.vertices.size());
    for (const MeshVertex& v : m.vertices) {
        Vec3 q = skin[v.joint[0]].transform_point(v.position) * v.weight[0];
        for (int k = 1; k < MeshVertex::kInfluences; ++k)
            if (v.weight[k] != 0) q = q + skin[v.joint[k]].transform_point(v.position) * v.weight[k];
        out.push_back(q);
    }
    return out;
}

}  // namespace

// ── Picking ─────────────────────────────────────────────────────────────────

Hit pick(const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, const Ray& ray) {
    const Vec3 o = place.to_figure(ray.origin), d = place.dir_to_figure(ray.dir);
    const std::vector<Vec3> pos = skinned_positions(s, m, p);
    Hit hit;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3) {
        // Moller-Trumbore, both faces.
        const Vec3 &a = pos[m.indices[i]], &b = pos[m.indices[i + 1]], &c = pos[m.indices[i + 2]];
        const Vec3 e1 = b - a, e2 = c - a, pv = cross(d, e2);
        const double det = dot(e1, pv);
        if (std::fabs(det) < 1e-14) continue;
        const double inv = 1.0 / det;
        const Vec3 tv = o - a;
        const double u = dot(tv, pv) * inv;
        if (u < 0 || u > 1) continue;
        const Vec3 qv = cross(tv, e1);
        const double v = dot(d, qv) * inv;
        if (v < 0 || u + v > 1) continue;
        const double t = dot(e2, qv) * inv;
        if (t > 1e-6 && t < best) {
            best = t;
            hit.joint = m.vertices[m.indices[i]].pick;
        }
    }
    if (hit.joint >= 0) {
        hit.t = best;
        hit.point = ray.origin + ray.dir * best;
    }
    return hit;
}

// ── Rotating ────────────────────────────────────────────────────────────────

void rotate_joint(const Skeleton& s, Pose& p, J j, const Vec3& axis, double radians) {
    const WorldPose w = forward_kinematics(s, p);
    const int i = static_cast<int>(j);
    const int parent = s.joints[i].parent;
    const Quat parent_rot = parent < 0 ? Quat{} : w.rotation[parent];
    const Quat turned = Quat::axis_angle(axis, radians) * w.rotation[i];
    const Quat local = (parent_rot.conjugate() * turned).normalized();
    p.rotation[i] = parent < 0 ? local : clamp_to_limits(s.joints[i], local);
}

std::array<Vec3, 3> joint_axes(const WorldPose& w, J j) {
    const Quat& r = w.rot(j);
    return {r.rotate({1, 0, 0}), r.rotate({0, 1, 0}), r.rotate({0, 0, 1})};
}

// ── Resets and limbs ────────────────────────────────────────────────────────

std::vector<J> limb_of(J j) {
    switch (j) {
    case J::ClavicleL: case J::ShoulderL: case J::ElbowL: case J::WristL: case J::ThumbL:
        return {J::ClavicleL, J::ShoulderL, J::ElbowL, J::WristL, J::ThumbL};
    case J::ClavicleR: case J::ShoulderR: case J::ElbowR: case J::WristR: case J::ThumbR:
        return {J::ClavicleR, J::ShoulderR, J::ElbowR, J::WristR, J::ThumbR};
    case J::HipL: case J::KneeL: case J::AnkleL: case J::ToeL: return {J::HipL, J::KneeL, J::AnkleL, J::ToeL};
    case J::HipR: case J::KneeR: case J::AnkleR: case J::ToeR: return {J::HipR, J::KneeR, J::AnkleR, J::ToeR};
    case J::Abdomen: case J::Chest: case J::Neck: case J::Head: return {J::Abdomen, J::Chest, J::Neck, J::Head};
    default: return {J::Pelvis};
    }
}

void reset_joints(Pose& p, std::span<const J> joints) {
    for (J j : joints) {
        p[j] = Quat{};
        if (j == J::Pelvis) p.root_offset = {};
    }
}

void reset_all(Pose& p) { p = Pose{}; }

double lowest_point(const Skeleton& s, const Mesh& m, const Pose& p) {
    double lo = std::numeric_limits<double>::infinity();
    for (const Vec3& v : skinned_positions(s, m, p)) lo = std::min(lo, v.y);
    return lo;
}

void settle_on_floor(const Skeleton& s, const Mesh& m, Pose& p) { p.root_offset.y -= lowest_point(s, m, p); }

// ── Pose presets ────────────────────────────────────────────────────────────

std::string_view pose_preset_name(PosePreset p) {
    switch (p) {
    case PosePreset::Standing:     return "Standing";
    case PosePreset::Contrapposto: return "Contrapposto";
    case PosePreset::Walking:      return "Walking";
    case PosePreset::Running:      return "Running";
    case PosePreset::Sitting:      return "Sitting";
    case PosePreset::Kneeling:     return "Kneeling";
    case PosePreset::Reaching:     return "Reaching";
    case PosePreset::Crouching:    return "Crouching";
    case PosePreset::Lying:        return "Lying";
    }
    return {};
}

Pose pose_preset(const Skeleton& s, const Mesh& m, PosePreset preset) {
    Pose p;
    // Angles in degrees, (x, y, z) as in Pose.hpp, left side; sym() mirrors onto the right.
    auto set = [&](J j, Vec3 a) {
        p[j] = j == J::Pelvis ? from_angles(a) : clamp_to_limits(s[j], from_angles(a));
    };
    auto mirror_of = [](J j) {
        switch (j) {
        case J::ClavicleL: return J::ClavicleR; case J::ShoulderL: return J::ShoulderR; case J::ElbowL: return J::ElbowR;
        case J::WristL: return J::WristR;       case J::ThumbL: return J::ThumbR;       case J::HipL: return J::HipR;
        case J::KneeL: return J::KneeR;         case J::AnkleL: return J::AnkleR;       case J::ToeL: return J::ToeR;
        default: return j;
        }
    };
    auto right = [&](J left_joint, Vec3 a) { set(mirror_of(left_joint), {a.x, -a.y, -a.z}); };
    auto sym = [&](J j, Vec3 a) { set(j, a); right(j, a); };
    bool feet_on_floor = false;  // sitting: ankles at standing height instead of the lowest point on the floor

    switch (preset) {
    case PosePreset::Standing:
        sym(J::ShoulderL, {0, 0, 7});
        sym(J::ElbowL, {-10, 0, 0});
        break;
    case PosePreset::Contrapposto:  // weight on the left leg
        set(J::Pelvis, {0, 6, 6});
        set(J::Abdomen, {0, -2, -3});
        set(J::Chest, {0, -6, -7});
        set(J::Head, {-4, 10, 5});
        set(J::HipL, {0, 0, -4});
        right(J::HipL, {-12, 8, 6});
        right(J::KneeL, {22, 0, 0});
        right(J::AnkleL, {10, 0, 0});
        set(J::ShoulderL, {5, 0, 8});
        set(J::ElbowL, {-12, 0, 0});
        right(J::ShoulderL, {-5, 0, 6});
        right(J::ElbowL, {-25, 0, 0});
        break;
    case PosePreset::Walking:  // left foot forward, right arm forward
        set(J::Pelvis, {0, 6, 0});
        set(J::Chest, {0, -10, 0});
        set(J::HipL, {-24, 0, 0});
        set(J::KneeL, {6, 0, 0});
        set(J::AnkleL, {-5, 0, 0});
        right(J::HipL, {14, 0, 0});
        right(J::KneeL, {22, 0, 0});
        right(J::AnkleL, {18, 0, 0});
        set(J::ShoulderL, {20, 0, 6});
        set(J::ElbowL, {-12, 0, 0});
        right(J::ShoulderL, {-22, 0, 6});
        right(J::ElbowL, {-30, 0, 0});
        break;
    case PosePreset::Running:
        set(J::Pelvis, {8, 10, 0});
        set(J::Abdomen, {6, 0, 0});
        set(J::Chest, {0, -18, 0});
        set(J::Head, {-12, 8, 0});
        set(J::HipL, {-60, 0, 0});
        set(J::KneeL, {75, 0, 0});
        set(J::AnkleL, {10, 0, 0});
        right(J::HipL, {20, 0, 0});
        right(J::KneeL, {55, 0, 0});
        right(J::AnkleL, {35, 0, 0});
        set(J::ShoulderL, {40, 0, 10});
        set(J::ElbowL, {-85, 0, 0});
        right(J::ShoulderL, {-50, 0, 8});
        right(J::ElbowL, {-95, 0, 0});
        break;
    case PosePreset::Sitting:  // on a seat at knee height
        sym(J::HipL, {-90, 0, 4});
        sym(J::KneeL, {90, 0, 0});
        set(J::Abdomen, {6, 0, 0});
        sym(J::ShoulderL, {-25, 0, 8});
        sym(J::ElbowL, {-55, 0, 0});
        sym(J::WristL, {0, 0, 0});
        feet_on_floor = true;
        break;
    case PosePreset::Kneeling:  // upright on both knees, tops of the feet down
        sym(J::HipL, {0, 0, 3});
        sym(J::KneeL, {90, 0, 0});
        sym(J::AnkleL, {45, 0, 0});
        sym(J::ShoulderL, {0, 0, 8});
        sym(J::ElbowL, {-15, 0, 0});
        break;
    case PosePreset::Reaching:  // right arm up and forward
        set(J::Abdomen, {-5, 0, 6});
        set(J::Chest, {-8, -10, 6});
        set(J::Head, {-20, -5, 0});
        right(J::ClavicleL, {0, 0, 20});
        right(J::ShoulderL, {-150, 0, 12});
        right(J::ElbowL, {-8, 0, 0});
        set(J::ShoulderL, {0, 0, 14});
        set(J::ElbowL, {-20, 0, 0});
        right(J::HipL, {8, 0, 0});
        right(J::KneeL, {10, 0, 0});
        right(J::AnkleL, {25, 0, 0});
        break;
    case PosePreset::Crouching:
        sym(J::HipL, {-105, 0, 10});
        sym(J::KneeL, {135, 0, 0});
        sym(J::AnkleL, {-35, 0, 0});
        set(J::Abdomen, {25, 0, 0});
        set(J::Chest, {15, 0, 0});
        set(J::Neck, {-25, 0, 0});
        set(J::Head, {-20, 0, 0});
        sym(J::ShoulderL, {-45, 0, 12});
        sym(J::ElbowL, {-70, 0, 0});
        break;
    case PosePreset::Lying:  // on the back, face up
        set(J::Pelvis, {-90, 0, 0});
        sym(J::ShoulderL, {0, 0, 12});
        sym(J::ElbowL, {-10, 0, 0});
        sym(J::HipL, {0, 0, 4});
        sym(J::AnkleL, {30, 0, 0});
        break;
    }

    if (feet_on_floor) {
        const WorldPose w = forward_kinematics(s, p);
        const double ankle = std::min(w.pos(J::AnkleL).y, w.pos(J::AnkleR).y);
        p.root_offset.y += s.rest_world(J::AnkleL).y - ankle;
    } else {
        settle_on_floor(s, m, p);
    }
    return p;
}

}  // namespace mannequin

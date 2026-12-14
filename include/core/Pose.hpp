#pragma once
#include "core/Math.hpp"
#include "core/Skeleton.hpp"

#include <array>
#include <string_view>

// Pose -- one rotation per joint, plus where the pelvis has moved. A pose is
// separate from the body (SPEC principle 3): the same Pose applies to any
// Skeleton, and files store it by joint name.
//
// Frames: at rest every joint's local frame is the figure's frame (x to the
// figure's left, y up, z forward). A joint's rotation is applied in its
// parent's frame and turns everything below it.
//
// Limits use swing-twist, not Euler angles. A rotation q is split as
// q = swing * twist, where twist is about local y (along a hanging limb, or up
// the spine) and swing has its axis in the xz plane. The three numbers are
//   x  the swing's rotation vector, x component, degrees
//   y  the twist, degrees
//   z  the swing's rotation vector, z component, degrees
// so a pure bend about x or z reads exactly as that angle, a shoulder can
// swing past 90 degrees without gimbal lock, and a hinge (one free axis) is
// exactly a rotation about that axis. Each number is clamped to the joint's
// Limits; the swing is also kept under 180 degrees.
namespace mannequin {

struct Pose {
    Vec3 root_offset{};                     // pelvis moved from rest, metres, figure frame
    std::array<Quat, kJointCount> rotation{};  // local rotation per joint

    Quat& operator[](J j) { return rotation[static_cast<int>(j)]; }
    const Quat& operator[](J j) const { return rotation[static_cast<int>(j)]; }
};

// Where every joint is, in the figure's frame (placement in the scene is
// applied on top by the renderer).
struct WorldPose {
    std::array<Vec3, kJointCount> position{};
    std::array<Quat, kJointCount> rotation{};

    const Vec3& pos(J j) const { return position[static_cast<int>(j)]; }
    const Quat& rot(J j) const { return rotation[static_cast<int>(j)]; }
};

WorldPose forward_kinematics(const Skeleton& s, const Pose& p);

// Per-joint matrices for GPU skinning: a vertex at rest position v, weighted
// to joint i, draws at skin[i] * v.
std::array<Mat4, kJointCount> skinning_matrices(const Skeleton& s, const WorldPose& w);

// ── Limits ──────────────────────────────────────────────────────────────────
Vec3 to_angles(const Quat& q);         // degrees (swing x, twist y, swing z)
Quat from_angles(const Vec3& degrees);
Quat clamp_to_limits(const Joint& j, const Quat& q);
bool within_limits(const Joint& j, const Quat& q, double tolerance_deg = 1e-6);
void clamp_pose(const Skeleton& s, Pose& p);  // every joint but the root

// ── Names, mirroring ────────────────────────────────────────────────────────
int find_joint(const Skeleton& s, std::string_view name);  // -1 if absent
int mirror_joint(const Skeleton& s, int i);                // "x.L" <-> "x.R"; centre joints map to themselves
Quat mirror_rotation(const Quat& q);                       // reflected through the figure's midplane (x = 0)

enum class Side { Left, Right };

Pose mirrored(const Skeleton& s, const Pose& p);       // the whole pose, L <-> R
void copy_side(const Skeleton& s, Pose& p, Side from); // one side onto the other, mirrored

}  // namespace mannequin

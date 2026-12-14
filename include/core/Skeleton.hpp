#pragma once
#include "core/Body.hpp"
#include "core/Math.hpp"

#include <array>
#include <string_view>

// Skeleton -- 23 joints with parents, rest offsets and anatomical limits.
//
// Coordinates: metres, y up, the figure stands on y = 0 facing +z, so the
// figure's LEFT is +x. Rest pose: standing, arms hanging at the sides, palms in.
//
// The joint table is data: posable fingers (v2) are new rows, not new code.
namespace mannequin {

enum class J : int {
    Pelvis, Abdomen, Chest, Neck, Head,
    ClavicleL, ShoulderL, ElbowL, WristL, ThumbL,
    ClavicleR, ShoulderR, ElbowR, WristR, ThumbR,
    HipL, KneeL, AnkleL, ToeL,
    HipR, KneeR, AnkleR, ToeR,
    Count
};
constexpr int kJointCount = static_cast<int>(J::Count);

// Per-axis limits in degrees: swing about the joint's local x (flex/extend),
// twist about y (along a hanging limb or the spine) and swing about z (side
// bend / abduction). min == max == 0 locks an axis. How a rotation is split
// into these three numbers is in Pose.hpp (swing-twist, not Euler).
struct Limits {
    Vec3 min, max;
};

struct Joint {
    std::string_view name;
    int parent;      // -1 for the root; always lower than this joint's index
    Vec3 offset;     // rest position relative to the parent (root: absolute)
    Limits limits;
    bool hinge;      // one free axis (elbow, knee)
};

// Points that are not joints but that proportions are checked against.
struct Landmarks {
    double crown, chin, shoulder, elbow, wrist, fingertip, hip, knee, ankle;
    double foot_length, shoulder_width;
};

struct Skeleton {
    std::array<Joint, kJointCount> joints{};
    Landmarks landmarks{};

    const Joint& operator[](J j) const { return joints[static_cast<int>(j)]; }
    Vec3 rest_world(J j) const;  // sum of offsets up the chain
};

Skeleton build_rest_skeleton(const BodyParams& body);

}  // namespace mannequin

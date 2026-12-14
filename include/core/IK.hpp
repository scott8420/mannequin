#pragma once
#include "core/Pose.hpp"

// Two-bone IK for arms and legs (analytic), and foot pinning.
//
// All positions are in the figure's frame, as forward_kinematics returns them.
namespace mannequin {

enum class Limb { ArmL, ArmR, LegL, LegR };

struct LimbJoints {
    J root, mid, end;  // shoulder, elbow, wrist / hip, knee, ankle
};
LimbJoints limb_joints(Limb limb);

// A pole a little behind the elbow or in front of the knee, in the frame of
// the limb's parent (chest side for arms, pelvis for legs), so the default
// bend is the natural one.
Vec3 default_pole(const Skeleton& s, const WorldPose& w, Limb limb);

struct IkResult {
    bool reached = false;  // end joint within 0.1 mm of the target
    double error = 0;      // metres from the target after limits
};

// Moves the limb's root and mid joints so its end joint lands on target,
// bending in the plane toward pole. If the target is out of reach the limb
// points straight at it. The end joint keeps its world rotation (end_world if
// given, otherwise the one it had), so a dragged hand or a pinned foot does
// not turn. Every joint stays within its limits.
IkResult solve_two_bone(const Skeleton& s, Pose& p, Limb limb, const Vec3& target, const Vec3& pole,
                        const Quat* end_world = nullptr);

// Foot pinning: remember where a hand or foot is, then put it back after the
// rest of the pose changes (move the pelvis and the feet stay planted).
struct Pin {
    Limb limb;
    Vec3 position;
    Quat rotation;
};
Pin capture_pin(const WorldPose& w, Limb limb);
IkResult apply_pin(const Skeleton& s, Pose& p, const Pin& pin);

// Both feet stay where they were in `before`.
void keep_feet_planted(const Skeleton& s, Pose& p, const Pose& before);

}  // namespace mannequin

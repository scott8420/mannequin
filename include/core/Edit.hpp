#pragma once
#include "core/Camera.hpp"
#include "core/Mesh.hpp"
#include "core/Pose.hpp"
#include "core/Scene.hpp"

#include <span>
#include <string>
#include <vector>

// Edit -- the posing operations the UI drives, kept here so they are tested
// headless: picking, rotating a joint by a world axis, resets, limbs, undo.
namespace mannequin {

// ── Picking ─────────────────────────────────────────────────────────────────
struct Hit {
    int joint = -1;   // the joint a click selects (MeshVertex::pick), -1 for a miss
    double t = 0;     // distance along the ray
    Vec3 point{};     // world position of the hit
};

// Casts a world ray against the posed, placed mesh (CPU, exact triangles).
Hit pick(const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, const Ray& ray);

// ── Rotating ────────────────────────────────────────────────────────────────
// Turns joint j by `radians` about an axis given in the figure's frame
// (world axis through the placement), then clamps to the limits. For the root
// the turn is unclamped.
void rotate_joint(const Skeleton& s, Pose& p, J j, const Vec3& axis_figure, double radians);

// The three ring axes of a joint, in the figure's frame: its own x (flex),
// y (twist, along the bone) and z (side), as posed.
std::array<Vec3, 3> joint_axes(const WorldPose& w, J j);

// ── Resets and limbs ────────────────────────────────────────────────────────
// The chain a joint belongs to: an arm (clavicle..thumb), a leg (hip..toe),
// the spine (abdomen..head) or the root alone.
std::vector<J> limb_of(J j);
void reset_joints(Pose& p, std::span<const J> joints);
void reset_all(Pose& p);

// The figure's lowest point (posed, placed mesh) onto the floor.
void settle_on_floor(const Skeleton& s, const Mesh& m, Pose& p);
double lowest_point(const Skeleton& s, const Mesh& m, const Pose& p);

// ── Undo / redo ─────────────────────────────────────────────────────────────
// Snapshots of a small state (a figure: body, pose, placement). Commits with
// the same non-empty merge key in a row become one step, so dragging a slider
// or a ring is one undo.
template <class T>
class History {
public:
    explicit History(T initial = {}) : current_(std::move(initial)) {}

    const T& current() const { return current_; }
    bool can_undo() const { return !undo_.empty(); }
    bool can_redo() const { return !redo_.empty(); }

    void commit(const T& state, const std::string& merge_key = {}) {
        if (merge_key.empty() || merge_key != last_key_ || undo_.empty()) {
            undo_.push_back(current_);
            if (undo_.size() > kLimit) undo_.erase(undo_.begin());
        }
        current_ = state;
        last_key_ = merge_key;
        redo_.clear();
    }
    // Ends a merge run: the next commit is a new step even with the same key.
    void seal() { last_key_.clear(); }

    bool undo() {
        if (undo_.empty()) return false;
        redo_.push_back(current_);
        current_ = undo_.back();
        undo_.pop_back();
        last_key_.clear();
        return true;
    }
    bool redo() {
        if (redo_.empty()) return false;
        undo_.push_back(current_);
        current_ = redo_.back();
        redo_.pop_back();
        last_key_.clear();
        return true;
    }

private:
    static constexpr std::size_t kLimit = 500;
    T current_;
    std::vector<T> undo_, redo_;
    std::string last_key_;
};

// ── Pose presets ────────────────────────────────────────────────────────────
enum class PosePreset { Standing, Contrapposto, Walking, Running, Sitting, Kneeling, Reaching, Crouching, Lying };
constexpr PosePreset kPosePresets[] = {PosePreset::Standing, PosePreset::Contrapposto, PosePreset::Walking,
                                       PosePreset::Running,  PosePreset::Sitting,      PosePreset::Kneeling,
                                       PosePreset::Reaching, PosePreset::Crouching,    PosePreset::Lying};
std::string_view pose_preset_name(PosePreset p);
// Any figure: joints within limits, standing (or lying, kneeling...) on the
// floor. Sitting sits on an invisible seat at knee height, feet on the floor.
Pose pose_preset(const Skeleton& s, const Mesh& m, PosePreset p);

}  // namespace mannequin

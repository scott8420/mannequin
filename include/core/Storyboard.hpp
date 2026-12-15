#pragma once
#include "core/Camera.hpp"
#include "core/Mesh.hpp"
#include "core/Pose.hpp"
#include "core/Scene.hpp"

#include <string>
#include <string_view>
#include <vector>

// Storyboard -- the camera in a board artist's terms: shot sizes and angles
// that frame a figure, frame guides, saved shots, measuring, and the
// drafting overlays (landmark levels, box mode).
namespace mannequin {

// ── Shot presets ────────────────────────────────────────────────────────────
enum class ShotSize { ExtremeCloseUp, CloseUp, MediumCloseUp, Medium, Cowboy, Full, Long };
enum class ShotHeight { EyeLevel, Low, High, WormsEye, BirdsEye };
enum class ShotFacing { Front, ThreeQuarter, Profile, Back };

constexpr ShotSize kShotSizes[] = {ShotSize::ExtremeCloseUp, ShotSize::CloseUp, ShotSize::MediumCloseUp, ShotSize::Medium,
                                   ShotSize::Cowboy, ShotSize::Full, ShotSize::Long};
constexpr ShotHeight kShotHeights[] = {ShotHeight::EyeLevel, ShotHeight::Low, ShotHeight::High, ShotHeight::WormsEye,
                                       ShotHeight::BirdsEye};
constexpr ShotFacing kShotFacings[] = {ShotFacing::Front, ShotFacing::ThreeQuarter, ShotFacing::Profile, ShotFacing::Back};

std::string_view shot_size_name(ShotSize s);
std::string_view shot_height_name(ShotHeight h);
std::string_view shot_facing_name(ShotFacing f);

double shot_pitch_deg(ShotHeight h);   // camera pitch: positive looks down
double shot_yaw_deg(ShotFacing f);     // around the figure from its front, toward its left
constexpr double kDutchDeg = 15;

// The part of the posed figure a shot size keeps in frame: posed, placed
// mesh vertices whose standing height is in the size's band (heads below
// the crown), so a medium shot of a seated figure still cuts at the waist.
std::vector<Vec3> shot_points(const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, ShotSize size);

// Points the camera from the facing and height (relative to the figure's
// heading), sets the roll, and frames the size. Leaves the lens alone and
// turns orthographic off.
struct Rect;
void frame_shot(Camera& c, const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, ShotSize size,
                ShotHeight height, ShotFacing facing, bool dutch, double aspect, const Rect* guide = nullptr);

// ── Orthographic views ──────────────────────────────────────────────────────
enum class OrthoView { Front, Side, Back, Top };
std::string_view ortho_view_name(OrthoView v);
// Square to the figure (its heading), orthographic, the whole figure in view.
void frame_ortho(Camera& c, const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, OrthoView v,
                 double aspect, const Rect* guide = nullptr);
// Keep the camera's direction; frame the whole posed figure (inside the guide, if any).
void frame_all(Camera& c, const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, double aspect,
               const Rect* guide = nullptr);

// ── Frame guides ────────────────────────────────────────────────────────────
struct FrameAspect {
    std::string_view name;
    double ratio;   // width / height; 0 = no guide
};
constexpr FrameAspect kFrameAspects[] = {{"Off", 0},       {"16:9", 16.0 / 9}, {"2.39:1", 2.39}, {"1.85:1", 1.85},
                                         {"4:3", 4.0 / 3}, {"1:1", 1.0}};

struct Rect {
    double x0 = -1, y0 = -1, x1 = 1, y1 = 1;   // NDC
};
// The largest rectangle of `ratio` centred in a view of `view_aspect`; the
// whole view for ratio <= 0. `inset` shrinks it about its centre (0.9 = title safe).
Rect frame_rect(double view_aspect, double ratio, double inset = 1.0);
// A frame aspect by name: a preset name ("2.39:1"), or any "W:H" / "W" such as
// "1.50:1"; 0 for "Off" or anything unreadable. aspect_name is the inverse
// (a preset's name when it matches, else "W.WW:1").
double aspect_ratio(std::string_view name);
std::string aspect_name(double ratio);
// Maps `r` onto the whole of NDC: multiply a projection by it to render just the frame.
Mat4 crop_matrix(const Rect& r);
constexpr double kActionSafe = 0.93, kTitleSafe = 0.90;   // SMPTE ST 2046-1

// ── Transfer grid ───────────────────────────────────────────────────────────
// The grid method for copying a drawing onto another page: square cells,
// `across` of them over the frame's width, rows from the top down (the last
// row may be cut short). Positions are 0..1 across and down the frame, both
// edges included. frame_aspect = frame width / height.
struct TransferGrid {
    std::vector<double> xs, ys;
};
constexpr int kGridSizes[] = {0, 3, 4, 6, 8, 10, 12, 16};   // 0 = off
// A custom grid can be 2 to kGridMax across; transfer_grid clamps to that.
constexpr int kGridMin = 2, kGridMax = 64;
TransferGrid transfer_grid(int across, double frame_aspect);

// ── Saved shots ─────────────────────────────────────────────────────────────
std::string shot_name(int index);   // 1A, 1B ... 1Z, 2A ...
Shot shot_from_camera(const Camera& c, std::string name, std::string aspect);
Camera camera_from_shot(const Shot& s);

// ── Measuring ───────────────────────────────────────────────────────────────
struct Measurement {
    double metres = 0;
    double heads = 0;        // in the figure's head heights
    double angle_deg = 0;    // from horizontal, 0 .. 90
};
Measurement measure(const Vec3& a, const Vec3& b, double head_height);

// ── Drafting overlays ───────────────────────────────────────────────────────
struct Level {
    std::string_view name;
    double height;   // metres above the floor, standing
};
// The levels an artist checks, top to bottom: crown, chin, nipples, navel,
// crotch, fingertips, knee... (elbow and wrist too).
std::vector<Level> landmark_levels(const Skeleton& s);

// Each mesh part as its rest-pose bounding box, skinned like the part: the
// figure as boxes for construction drawing.
Mesh build_box_mesh(const Mesh& m);

}  // namespace mannequin

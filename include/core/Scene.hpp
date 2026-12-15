#pragma once
#include "core/Body.hpp"
#include "core/Pose.hpp"

#include <optional>
#include <string>
#include <vector>

// Scene -- what a .mannequin file holds. A list of figures from day one
// (SPEC principle 4), even while the v1 UI shows one.
namespace mannequin {

// Where a figure stands in the scene: on the ground plane, turned about y.
struct Placement {
    Vec3 position{};
    double heading_deg = 0;

    Quat rotation() const { return Quat::axis_angle({0, 1, 0}, deg2rad(heading_deg)); }
    Mat4 matrix() const { return Mat4::rigid(rotation(), position); }
    Vec3 to_world(const Vec3& p) const { return position + rotation().rotate(p); }
    Vec3 to_figure(const Vec3& p) const { return rotation().conjugate().rotate(p - position); }
    Vec3 dir_to_figure(const Vec3& d) const { return rotation().conjugate().rotate(d); }
};

struct Figure {
    std::string name = "Figure";
    BodyParams body{};
    Pose pose{};
    Placement placement{};
};

struct Light {
    bool on = true;
    Vec3 position{1.5, 2.5, 2.0};  // metres
    Vec3 color{1, 1, 1};           // linear RGB, 0..1
    double intensity = 1.0;
    double softness = 0.5;         // 0 hard .. 1 soft
    bool casts_shadow = false;     // only the key light does (one shadow map)
};

// A saved camera: a storyboard shot (1A, 1B...).
struct Shot {
    std::string name;
    Vec3 eye{0, 1.6, 4.0};
    Vec3 target{0, 1.0, 0};
    double focal_mm = 50;   // 35 mm equivalent
    double roll_deg = 0;    // Dutch tilt
    double ortho_height = 0; // > 0: an orthographic view this many metres tall
    std::string aspect = "16:9";
};

// Blue: non-photo blue lines and tones on white, to print and ink over.
enum class Style { Shaded, Ink, ShadedInk, Cel, Blue };

struct Scene {
    std::vector<Figure> figures;
    std::vector<Light> lights;
    std::vector<Shot> shots;
    std::optional<Shot> view;           // the camera as last left (name unused)
    Style style = Style::Shaded;
    double ambient = 0.25;
    double line_weight = 1.5;           // ink line width, pixels at 1x
    Vec3 line_color{0.08, 0.08, 0.10};  // sRGB
    int tones = 3;                      // cel and blue bands, 2..4
};

// What a new scene opens as: one standing adult, a key light that casts the shadow.
Scene default_scene();

}  // namespace mannequin

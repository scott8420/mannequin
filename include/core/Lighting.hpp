#pragma once
#include "core/Math.hpp"
#include "core/Scene.hpp"

#include <array>
#include <string_view>
#include <vector>

// Lighting -- light presets placed around a figure, the key light's shadow
// camera, and the cel-shading tone steps. The renderer mirrors cel_tone in
// GLSL; everything here is tested headless.
namespace mannequin {

constexpr int kMaxLights = 4;   // SPEC 7: up to four lights, the key (first) casts the one shadow

enum class LightPreset { Key, KeyFill, Rembrandt, Rim, Below };
constexpr std::array kLightPresets{LightPreset::Key, LightPreset::KeyFill, LightPreset::Rembrandt, LightPreset::Rim,
                                   LightPreset::Below};
std::string_view light_preset_name(LightPreset p);

// A light's place around a figure: azimuth 0 is straight in front of the
// figure, positive toward the figure's left (+x when it faces +z); elevation
// is above the horizontal through `center`.
struct LightAngles {
    double azimuth_deg = 0, elevation_deg = 0, distance = 3;
};
Vec3 light_position(const Vec3& center, double facing_deg, const LightAngles& a);
LightAngles light_angles(const Vec3& center, double facing_deg, const Vec3& position);

// Where lights aim: the middle of the figure's height, at its feet's position.
Vec3 light_center(const Figure& f, double stature);

// A preset's lights (1 to 4, the first casts the shadow) and its ambient level.
struct LightRig {
    std::vector<Light> lights;
    double ambient = 0.25;
};
LightRig light_preset(LightPreset p, const Vec3& center, double facing_deg, double stature);

// The key light's shadow camera: a perspective view from the light at
// `center`, wide enough for a sphere of `radius` around it. Maps world points
// to clip space like Camera::projection * view.
Mat4 shadow_matrix(const Vec3& light, const Vec3& center, double radius);

// Cel shading: light level 0..1 (or more) stepped into `tones` bands (2..4).
// Returns the band's level, 0 < level <= 1; brighter light never gives a
// darker band.
double cel_tone(double light, int tones);

// Non-photo blue (#A4DDED, sRGB): light enough that copiers and scanners in
// line-art mode drop it, so it can be printed and inked over. The blue style
// draws its lines in this colour and its tones as tints of it, never darker.
constexpr Vec3 kNonPhotoBlue{164 / 255.0, 221 / 255.0, 237 / 255.0};
// How much of kNonPhotoBlue a blue-style tone carries, 0 (white, fully lit)
// to kBlueToneMax (darkest band), from the cel band of `light`. The body
// shader mirrors this.
constexpr double kBlueToneMax = 0.6;
double blue_tone(double light, int tones);
// The tone's sRGB colour: white mixed toward kNonPhotoBlue by blue_tone.
Vec3 blue_tone_color(double light, int tones);

}  // namespace mannequin

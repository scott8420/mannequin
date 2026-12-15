#include "core/Lighting.hpp"

#include <algorithm>
#include <cmath>

namespace mannequin {

std::string_view light_preset_name(LightPreset p) {
    switch (p) {
        case LightPreset::Key: return "Single key";
        case LightPreset::KeyFill: return "Key + fill";
        case LightPreset::Rembrandt: return "Rembrandt";
        case LightPreset::Rim: return "Rim / back";
        case LightPreset::Below: return "From below";
    }
    return "";
}

Vec3 light_position(const Vec3& center, double facing_deg, const LightAngles& a) {
    const double az = deg2rad(a.azimuth_deg + facing_deg), el = deg2rad(a.elevation_deg);
    return center + Vec3{std::sin(az) * std::cos(el), std::sin(el), std::cos(az) * std::cos(el)} * a.distance;
}

LightAngles light_angles(const Vec3& center, double facing_deg, const Vec3& position) {
    const Vec3 d = position - center;
    LightAngles a;
    a.distance = length(d);
    if (a.distance < 1e-12) return a;
    a.elevation_deg = rad2deg(std::asin(std::clamp(d.y / a.distance, -1.0, 1.0)));
    a.azimuth_deg = std::remainder(rad2deg(std::atan2(d.x, d.z)) - facing_deg, 360.0);
    return a;
}

Vec3 light_center(const Figure& f, double stature) {
    return f.placement.position + Vec3{0, 0.55 * stature, 0};
}

LightRig light_preset(LightPreset p, const Vec3& center, double facing_deg, double stature) {
    const double d = std::max(2.0, 1.7 * stature);
    auto make = [&](double az, double el, double intensity, double soft, Vec3 color = {1, 1, 1}, double dist = 0) {
        Light l;
        l.position = light_position(center, facing_deg, {az, el, dist > 0 ? dist : d});
        l.intensity = intensity;
        l.softness = soft;
        l.color = color;
        return l;
    };
    const Vec3 warm{1.0, 0.95, 0.88}, cool{0.82, 0.88, 1.0};
    LightRig rig;
    switch (p) {
        case LightPreset::Key:
            rig.lights = {make(40, 35, 1.0, 0.5)};
            rig.ambient = 0.25;
            break;
        case LightPreset::KeyFill:
            rig.lights = {make(40, 35, 1.0, 0.5, warm), make(-55, 10, 0.35, 0.9, cool)};
            rig.ambient = 0.18;
            break;
        case LightPreset::Rembrandt:   // high and to the side: a lit triangle on the shadow cheek
            rig.lights = {make(55, 45, 1.15, 0.3, warm), make(-60, 5, 0.12, 1.0, cool)};
            rig.ambient = 0.10;
            break;
        case LightPreset::Rim:         // two lights behind, edges glowing; a weak front fill
            rig.lights = {make(150, 30, 1.2, 0.3), make(-150, 30, 0.9, 0.3), make(0, 10, 0.22, 1.0, cool)};
            rig.ambient = 0.12;
            break;
        case LightPreset::Below:       // a footlight: low in front, kept above the floor
            rig.lights = {make(10, -25, 1.0, 0.4, warm, std::min(d, 0.9 * center.y / std::sin(deg2rad(25))))};
            rig.ambient = 0.15;
            break;
    }
    for (std::size_t i = 0; i < rig.lights.size(); ++i) rig.lights[i].casts_shadow = i == 0;
    return rig;
}

Mat4 shadow_matrix(const Vec3& light, const Vec3& center, double radius) {
    const Vec3 f = normalize(center - light);
    const Vec3 up = std::fabs(f.y) > 0.99 ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
    const Vec3 r = normalize(cross(f, up)), u = cross(r, f);
    Mat4 view;
    const double v[16] = {r.x, u.x, -f.x, 0, r.y, u.y, -f.y, 0, r.z, u.z, -f.z, 0,
                          -dot(r, light), -dot(u, light), dot(f, light), 1};
    for (int i = 0; i < 16; ++i) view.m[i] = static_cast<float>(v[i]);

    const double dist = length(center - light);
    const double half = std::asin(std::clamp(radius / std::max(dist, radius * 1.0001), 0.0, 0.999));
    const double t = 1.0 / std::tan(half);
    const double n = std::max(0.05, dist - radius), fa = dist + 2 * radius;
    Mat4 proj;
    for (float& x : proj.m) x = 0;
    proj.m[0] = static_cast<float>(t);
    proj.m[5] = static_cast<float>(t);
    proj.m[10] = static_cast<float>((fa + n) / (n - fa));
    proj.m[11] = -1;
    proj.m[14] = static_cast<float>(2 * fa * n / (n - fa));
    return proj * view;
}

double cel_tone(double light, int tones) {
    tones = std::clamp(tones, 2, 4);
    const double x = std::clamp(light, 0.0, 1.0);
    // Band k of tones covers [k/tones, (k+1)/tones); its level is the band's top.
    const int k = std::min(tones - 1, static_cast<int>(std::floor(x * tones)));
    return 0.25 + 0.75 * double(k + 1) / tones;
}

double blue_tone(double light, int tones) {
    // The darkest band of 2..4 tones sits at 0.4375..0.625; scale so the
    // darkest possible band (0.25 + 0.75 / 4) reaches kBlueToneMax.
    const double level = cel_tone(light, tones);
    return kBlueToneMax * (1.0 - level) / (1.0 - (0.25 + 0.75 / 4));
}

Vec3 blue_tone_color(double light, int tones) {
    const double t = blue_tone(light, tones);
    const Vec3 white{1, 1, 1};
    return white + (kNonPhotoBlue - white) * t;
}

}  // namespace mannequin

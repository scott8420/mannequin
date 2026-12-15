#include "core/Storyboard.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <format>
#include <limits>

namespace mannequin {
namespace {

struct Band {
    double top, bottom;   // heads below the crown kept in frame
    double fill;          // how much of the frame it fills
};

Band band(ShotSize s) {
    constexpr double kAll = std::numeric_limits<double>::infinity();
    switch (s) {
    case ShotSize::ExtremeCloseUp: return {0.30, 1.05, 0.98};  // brow to chin
    case ShotSize::CloseUp:        return {0, 1.7, 0.92};      // head and the top of the chest
    case ShotSize::MediumCloseUp:  return {0, 2.4, 0.92};      // to mid chest
    case ShotSize::Medium:         return {0, 3.4, 0.92};      // to the waist
    case ShotSize::Cowboy:         return {0, 5.2, 0.94};      // to mid thigh
    case ShotSize::Full:           return {0, kAll, 0.86};     // head to toe
    case ShotSize::Long:           return {0, kAll, 0.30};     // the figure small in its space
    }
    return {0, kAll, 0.86};
}

std::vector<Vec3> posed_points(const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place,
                               double y_min, double y_max) {
    const auto skin = skinning_matrices(s, forward_kinematics(s, p));
    std::vector<Vec3> out;
    for (const MeshVertex& v : m.vertices)
        if (v.position.y >= y_min && v.position.y <= y_max)
        {
            Vec3 q{};
            for (int k = 0; k < MeshVertex::kInfluences; ++k)
                if (v.weight[k] != 0) q = q + skin[v.joint[k]].transform_point(v.position) * v.weight[k];
            out.push_back(place.to_world(q));
        }
    return out;
}

}  // namespace

// ── Shot presets ────────────────────────────────────────────────────────────

std::string_view shot_size_name(ShotSize s) {
    switch (s) {
    case ShotSize::ExtremeCloseUp: return "Extreme close-up";
    case ShotSize::CloseUp:        return "Close-up";
    case ShotSize::MediumCloseUp:  return "Medium close-up";
    case ShotSize::Medium:         return "Medium";
    case ShotSize::Cowboy:         return "Cowboy";
    case ShotSize::Full:           return "Full";
    case ShotSize::Long:           return "Long";
    }
    return {};
}

std::string_view shot_height_name(ShotHeight h) {
    switch (h) {
    case ShotHeight::EyeLevel: return "Eye level";
    case ShotHeight::Low:      return "Low";
    case ShotHeight::High:     return "High";
    case ShotHeight::WormsEye: return "Worm's-eye";
    case ShotHeight::BirdsEye: return "Bird's-eye";
    }
    return {};
}

std::string_view shot_facing_name(ShotFacing f) {
    switch (f) {
    case ShotFacing::Front:        return "Front";
    case ShotFacing::ThreeQuarter: return "3/4";
    case ShotFacing::Profile:      return "Profile";
    case ShotFacing::Back:         return "Back";
    }
    return {};
}

double shot_pitch_deg(ShotHeight h) {
    switch (h) {
    case ShotHeight::EyeLevel: return 0;
    case ShotHeight::Low:      return -20;
    case ShotHeight::High:     return 25;
    case ShotHeight::WormsEye: return -60;
    case ShotHeight::BirdsEye: return 80;
    }
    return 0;
}

double shot_yaw_deg(ShotFacing f) {
    switch (f) {
    case ShotFacing::Front:        return 0;
    case ShotFacing::ThreeQuarter: return 40;
    case ShotFacing::Profile:      return 90;
    case ShotFacing::Back:         return 180;
    }
    return 0;
}

std::vector<Vec3> shot_points(const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, ShotSize size) {
    const Band b = band(size);
    const double crown = s.landmarks.crown, H = crown - s.landmarks.chin;
    return posed_points(s, m, p, place, crown - b.bottom * H, crown - b.top * H + 1e-9);
}

void frame_shot(Camera& c, const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, ShotSize size,
                ShotHeight height, ShotFacing facing, bool dutch, double aspect, const Rect* guide) {
    c.ortho_height = 0;
    c.yaw_deg = std::remainder(place.heading_deg + shot_yaw_deg(facing), 360.0);
    c.pitch_deg = shot_pitch_deg(height);
    c.roll_deg = dutch ? kDutchDeg : 0;
    const Rect r = guide ? *guide : Rect{};
    c.fit(shot_points(s, m, p, place, size), aspect, band(size).fill, r.x1, r.y1);
}

// ── Orthographic views ──────────────────────────────────────────────────────

std::string_view ortho_view_name(OrthoView v) {
    switch (v) {
    case OrthoView::Front: return "Front";
    case OrthoView::Side:  return "Side";
    case OrthoView::Back:  return "Back";
    case OrthoView::Top:   return "Top";
    }
    return {};
}

void frame_ortho(Camera& c, const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, OrthoView v,
                 double aspect, const Rect* guide) {
    c.ortho_height = 1;
    c.roll_deg = 0;
    c.pitch_deg = v == OrthoView::Top ? 89 : 0;
    const double yaw = v == OrthoView::Side ? 90 : v == OrthoView::Back ? 180 : 0;
    c.yaw_deg = std::remainder(place.heading_deg + yaw, 360.0);
    c.distance = 10;
    const Rect r = guide ? *guide : Rect{};
    c.fit(posed_points(s, m, p, place, -1e9, 1e9), aspect, 0.9, r.x1, r.y1);
}

void frame_all(Camera& c, const Skeleton& s, const Mesh& m, const Pose& p, const Placement& place, double aspect,
               const Rect* guide) {
    const Rect r = guide ? *guide : Rect{};
    c.fit(posed_points(s, m, p, place, -1e9, 1e9), aspect, 0.86, r.x1, r.y1);
}

// ── Frame guides ────────────────────────────────────────────────────────────

Rect frame_rect(double view_aspect, double ratio, double inset) {
    Rect r;
    if (ratio > 0) {
        if (ratio > view_aspect) { r.y1 = view_aspect / ratio; r.y0 = -r.y1; }   // letterbox
        else { r.x1 = ratio / view_aspect; r.x0 = -r.x1; }                      // pillarbox
    }
    r.x0 *= inset; r.x1 *= inset; r.y0 *= inset; r.y1 *= inset;
    return r;
}

Mat4 crop_matrix(const Rect& r) {
    Mat4 m;
    m.m[0] = static_cast<float>(2 / (r.x1 - r.x0));
    m.m[5] = static_cast<float>(2 / (r.y1 - r.y0));
    m.m[12] = static_cast<float>(-(r.x1 + r.x0) / (r.x1 - r.x0));
    m.m[13] = static_cast<float>(-(r.y1 + r.y0) / (r.y1 - r.y0));
    return m;
}

// ── Saved shots ─────────────────────────────────────────────────────────────

std::string shot_name(int index) {
    return std::to_string(index / 26 + 1) + static_cast<char>('A' + index % 26);
}

TransferGrid transfer_grid(int across, double frame_aspect) {
    TransferGrid g;
    if (across <= 0 || !(frame_aspect > 0)) return g;
    across = std::min(across, kGridMax);
    for (int i = 0; i <= across; ++i) g.xs.push_back(double(i) / across);
    const double cell = frame_aspect / across;   // a cell's height as a fraction of the frame height
    for (int j = 0; j * cell < 1 - 1e-9; ++j) g.ys.push_back(j * cell);
    g.ys.push_back(1.0);
    return g;
}

double aspect_ratio(std::string_view name) {
    for (const FrameAspect& fa : kFrameAspects)
        if (fa.name == name) return fa.ratio;
    const std::string s(name);
    char* end = nullptr;
    const double w = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || !(w > 0)) return 0;
    double h = 1;
    if (*end == ':') {
        const char* hs = end + 1;
        h = std::strtod(hs, &end);
        if (end == hs || !(h > 0)) return 0;
    }
    if (*end != '\0') return 0;
    const double r = w / h;
    return r >= 0.2 && r <= 10 ? r : 0;
}

std::string aspect_name(double ratio) {
    if (!(ratio > 0)) return "Off";
    for (const FrameAspect& fa : kFrameAspects)
        if (fa.ratio > 0 && std::fabs(fa.ratio - ratio) < 1e-6) return std::string(fa.name);
    return std::format("{:.2f}:1", ratio);
}

Shot shot_from_camera(const Camera& c, std::string name, std::string aspect) {
    Shot s;
    s.name = std::move(name);
    s.eye = c.eye();
    s.target = c.target;
    s.focal_mm = c.focal_mm;
    s.roll_deg = c.roll_deg;
    s.ortho_height = c.ortho_height;
    s.aspect = std::move(aspect);
    return s;
}

Camera camera_from_shot(const Shot& s) {
    Camera c;
    c.target = s.target;
    const Vec3 d = s.eye - s.target;
    c.distance = std::max(length(d), 0.2);
    const Vec3 n = normalize(d);
    c.pitch_deg = rad2deg(std::asin(std::clamp(n.y, -1.0, 1.0)));
    c.yaw_deg = rad2deg(std::atan2(n.x, n.z));
    c.roll_deg = s.roll_deg;
    c.focal_mm = s.focal_mm;
    c.ortho_height = s.ortho_height;
    return c;
}

// ── Measuring ───────────────────────────────────────────────────────────────

Measurement measure(const Vec3& a, const Vec3& b, double head_height) {
    const Vec3 d = b - a;
    Measurement m;
    m.metres = length(d);
    m.heads = head_height > 0 ? m.metres / head_height : 0;
    m.angle_deg = rad2deg(std::atan2(std::fabs(d.y), std::hypot(d.x, d.z)));
    return m;
}

// ── Drafting overlays ───────────────────────────────────────────────────────

std::vector<Level> landmark_levels(const Skeleton& s) {
    const Landmarks& L = s.landmarks;
    const double H = L.crown - L.chin;
    std::vector<Level> v = {
        {"crown", L.crown},
        {"chin", L.chin},
        {"nipples", L.chin - H},
        {"navel", s.rest_world(J::Abdomen).y},
        {"crotch", s.rest_world(J::HipL).y - 0.02 * L.crown},
        {"elbow", L.elbow},
        {"wrist", L.wrist},
        {"fingertips", L.fingertip},
        {"knee", L.knee},
        {"ankle", L.ankle},
    };
    std::sort(v.begin(), v.end(), [](const Level& a, const Level& b) { return a.height > b.height; });
    return v;
}

Mesh build_box_mesh(const Mesh& m) {
    Mesh out;
    for (const MeshPart& part : m.parts) {
        Vec3 lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
        for (std::uint32_t i = part.first_vertex; i < part.first_vertex + part.vertex_count; ++i) {
            const Vec3& p = m.vertices[i].position;
            lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
            hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
        }
        const MeshVertex& like = m.vertices[part.first_vertex];
        const auto base_v = static_cast<std::uint32_t>(out.vertices.size());
        const auto base_i = static_cast<std::uint32_t>(out.indices.size());
        // Six faces: normal, then four corners counter-clockwise seen from outside.
        auto face = [&](Vec3 n, Vec3 a, Vec3 b, Vec3 c, Vec3 d) {
            const auto first = static_cast<std::uint32_t>(out.vertices.size());
            for (const Vec3& p : {a, b, c, d}) {
                MeshVertex v = like;
                v.position = p;
                v.normal = n;
                out.vertices.push_back(v);
            }
            out.indices.insert(out.indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
        };
        const double x0 = lo.x, y0 = lo.y, z0 = lo.z, x1 = hi.x, y1 = hi.y, z1 = hi.z;
        face({1, 0, 0}, {x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1});
        face({-1, 0, 0}, {x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0});
        face({0, 1, 0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0});
        face({0, -1, 0}, {x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1});
        face({0, 0, 1}, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1});
        face({0, 0, -1}, {x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0});
        out.parts.push_back({part.joint, part.pick, base_i, static_cast<std::uint32_t>(out.indices.size()) - base_i, base_v,
                             static_cast<std::uint32_t>(out.vertices.size()) - base_v});
    }
    return out;
}

}  // namespace mannequin

#include "core/Files.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace mannequin {
namespace {

using json = nlohmann::json;

json vec(const Vec3& v) { return json::array({v.x, v.y, v.z}); }
json quat(const Quat& q) { return json::array({q.w, q.x, q.y, q.z}); }

// Readers: a missing or mistyped field leaves `out` as it was.
void get(const json& j, const char* key, double& out) {
    if (auto it = j.find(key); it != j.end() && it->is_number()) out = it->get<double>();
}
void get(const json& j, const char* key, bool& out) {
    if (auto it = j.find(key); it != j.end() && it->is_boolean()) out = it->get<bool>();
}
void get(const json& j, const char* key, std::string& out) {
    if (auto it = j.find(key); it != j.end() && it->is_string()) out = it->get<std::string>();
}
bool numbers(const json& a, std::size_t n) {
    if (!a.is_array() || a.size() != n) return false;
    for (const json& e : a)
        if (!e.is_number()) return false;
    return true;
}
void get(const json& j, const char* key, Vec3& out) {
    if (auto it = j.find(key); it != j.end() && numbers(*it, 3))
        out = {(*it)[0].get<double>(), (*it)[1].get<double>(), (*it)[2].get<double>()};
}
bool to_quat(const json& a, Quat& out) {
    if (!numbers(a, 4)) return false;
    const Quat q{a[0].get<double>(), a[1].get<double>(), a[2].get<double>(), a[3].get<double>()};
    if (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z < 1e-12) return false;
    out = q.normalized();
    return true;
}

json parse(std::string_view text, const char* format) {
    json j;
    try {
        j = json::parse(text);
    } catch (const json::parse_error& e) {
        throw FileError(std::string("not a valid file: ") + e.what());
    }
    if (!j.is_object()) throw FileError("not a valid file: expected a JSON object");
    std::string fmt;
    get(j, "format", fmt);
    if (fmt != format) throw FileError("not a " + std::string(format) + " file");
    double version = 0;
    get(j, "version", version);
    if (version > kFileVersion)
        throw FileError("made by a newer Mannequin (file version " + std::to_string(int(version)) + ")");
    return j;
}

json header(const char* format) { return {{"format", format}, {"version", kFileVersion}}; }

// ── Body ────────────────────────────────────────────────────────────────────
json body_json(const BodyParams& b) {
    return {{"stature_cm", b.stature_cm}, {"heads", b.heads}, {"age", b.age},     {"build", b.build},
            {"mass", b.mass},             {"legs", b.legs},   {"arms", b.arms},   {"neck", b.neck},
            {"shoulders", b.shoulders},   {"hips", b.hips},
            {"style", b.style == BodyStyle::Anatomical ? "action-figure" : "wooden"}};
}
BodyParams body_from(const json& j) {
    BodyParams b;
    if (!j.is_object()) return b;
    get(j, "stature_cm", b.stature_cm); get(j, "heads", b.heads); get(j, "age", b.age);
    get(j, "build", b.build);           get(j, "mass", b.mass);   get(j, "legs", b.legs);
    get(j, "arms", b.arms);             get(j, "neck", b.neck);   get(j, "shoulders", b.shoulders);
    get(j, "hips", b.hips);
    std::string style;
    get(j, "style", style);
    if (style == "action-figure") b.style = BodyStyle::Anatomical;
    return b;
}

// ── Pose ────────────────────────────────────────────────────────────────────
json pose_json(const Skeleton& s, const Pose& p) {
    json joints = json::object();
    for (int i = 0; i < kJointCount; ++i) joints[std::string(s.joints[i].name)] = quat(p.rotation[i]);
    return {{"root_offset", vec(p.root_offset)}, {"joints", joints}};
}
Pose pose_from(const Skeleton& s, const json& j) {
    Pose p;
    if (!j.is_object()) return p;
    get(j, "root_offset", p.root_offset);
    if (auto it = j.find("joints"); it != j.end() && it->is_object())
        for (const auto& [name, value] : it->items()) {
            const int i = find_joint(s, name);
            if (i >= 0) to_quat(value, p.rotation[i]);
        }
    clamp_pose(s, p);
    return p;
}

// ── Scene parts ─────────────────────────────────────────────────────────────
constexpr const char* kStyleNames[] = {"shaded", "ink", "shaded+ink", "cel", "blue"};

json light_json(const Light& l) {
    return {{"on", l.on},           {"position", vec(l.position)}, {"color", vec(l.color)},
            {"intensity", l.intensity}, {"softness", l.softness},  {"casts_shadow", l.casts_shadow}};
}
Light light_from(const json& j) {
    Light l;
    get(j, "on", l.on); get(j, "position", l.position); get(j, "color", l.color);
    get(j, "intensity", l.intensity); get(j, "softness", l.softness); get(j, "casts_shadow", l.casts_shadow);
    return l;
}
json shot_json(const Shot& s) {
    return {{"name", s.name},         {"eye", vec(s.eye)},         {"target", vec(s.target)},
            {"focal_mm", s.focal_mm}, {"roll_deg", s.roll_deg},    {"ortho_height", s.ortho_height},
            {"aspect", s.aspect}};
}
Shot shot_from(const json& j) {
    Shot s;
    get(j, "name", s.name); get(j, "eye", s.eye); get(j, "target", s.target);
    get(j, "focal_mm", s.focal_mm); get(j, "roll_deg", s.roll_deg); get(j, "aspect", s.aspect);
    get(j, "ortho_height", s.ortho_height);
    return s;
}

template <class T, class F>
std::vector<T> list_from(const json& j, const char* key, F from) {
    std::vector<T> out;
    if (auto it = j.find(key); it != j.end() && it->is_array())
        for (const json& e : *it)
            if (e.is_object()) out.push_back(from(e));
    return out;
}

}  // namespace

std::string figure_to_json(const BodyParams& b) {
    json j = header("mannequin.figure");
    j["body"] = body_json(b);
    return j.dump(2);
}

BodyParams figure_from_json(std::string_view text) {
    const json j = parse(text, "mannequin.figure");
    return j.contains("body") ? body_from(j["body"]) : BodyParams{};
}

std::string pose_to_json(const Skeleton& s, const Pose& p) {
    json j = header("mannequin.pose");
    j.update(pose_json(s, p));
    return j.dump(2);
}

Pose pose_from_json(const Skeleton& s, std::string_view text) {
    return pose_from(s, parse(text, "mannequin.pose"));
}

std::string scene_to_json(const Scene& scene) {
    json j = header("mannequin.scene");
    json figures = json::array();
    for (const Figure& f : scene.figures) {
        const Skeleton s = build_rest_skeleton(f.body);
        figures.push_back({{"name", f.name},
                           {"body", body_json(f.body)},
                           {"pose", pose_json(s, f.pose)},
                           {"placement", {{"position", vec(f.placement.position)},
                                          {"heading_deg", f.placement.heading_deg}}}});
    }
    j["figures"] = figures;
    j["lights"] = json::array();
    for (const Light& l : scene.lights) j["lights"].push_back(light_json(l));
    j["shots"] = json::array();
    for (const Shot& s : scene.shots) j["shots"].push_back(shot_json(s));
    if (scene.view) j["view"] = shot_json(*scene.view);
    j["style"] = kStyleNames[static_cast<int>(scene.style)];
    j["line_weight"] = scene.line_weight;
    j["line_color"] = vec(scene.line_color);
    j["tones"] = scene.tones;
    j["ambient"] = scene.ambient;
    return j.dump(2);
}

Scene scene_from_json(std::string_view text) {
    const json j = parse(text, "mannequin.scene");
    Scene scene;
    scene.figures = list_from<Figure>(j, "figures", [](const json& e) {
        Figure f;
        get(e, "name", f.name);
        if (e.contains("body")) f.body = body_from(e["body"]);
        if (e.contains("pose")) f.pose = pose_from(build_rest_skeleton(f.body), e["pose"]);
        if (auto it = e.find("placement"); it != e.end() && it->is_object()) {
            get(*it, "position", f.placement.position);
            get(*it, "heading_deg", f.placement.heading_deg);
        }
        return f;
    });
    scene.lights = list_from<Light>(j, "lights", light_from);
    scene.shots = list_from<Shot>(j, "shots", shot_from);
    if (j.contains("view") && j["view"].is_object()) scene.view = shot_from(j["view"]);
    std::string style;
    get(j, "style", style);
    get(j, "line_weight", scene.line_weight);
    get(j, "line_color", scene.line_color);
    double tones = scene.tones;
    get(j, "tones", tones);
    scene.tones = std::clamp(static_cast<int>(std::lround(tones)), 2, 4);
    for (int i = 0; i < int(std::size(kStyleNames)); ++i)
        if (style == kStyleNames[i]) scene.style = static_cast<Style>(i);
    get(j, "ambient", scene.ambient);
    return scene;
}

std::string read_text(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw FileError("can't open " + path.string());
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

void write_text(const std::filesystem::path& path, std::string_view text) {
    std::filesystem::path tmp = path;
    tmp += ".tmp";
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) throw FileError("can't write " + tmp.string());
        out.write(text.data(), static_cast<std::streamsize>(text.size()));
        out.flush();
        if (!out) throw FileError("can't write " + tmp.string());
    }
    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        throw FileError("can't save " + path.string());
    }
}

}  // namespace mannequin

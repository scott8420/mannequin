#include "ui/Viewport.hpp"
#include "ui/Timing.hpp"

#include <epoxy/gl.h>
#include <gtk/gtk.h>
#include <giomm/resource.h>
#include <glibmm/main.h>
#include <gtkmm/eventcontrollerkey.h>
#include <gtkmm/eventcontrollermotion.h>
#include <gtkmm/eventcontrollerscroll.h>
#include <gtkmm/gestureclick.h>
#include <gtkmm/gesturedrag.h>
#include <gtkmm/gesturezoom.h>

#include <gdk/gdk.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <format>
#include <vector>

namespace mannequin {
namespace {

constexpr const char* kShaderPath = "/io/github/scott8420/Mannequin/shaders/";
constexpr double kLenses[] = {18, 24, 28, 35, 50, 85, 135, 200};
constexpr double kRingPixels = 70;      // ring radius on screen
constexpr double kRingGrabPixels = 8;   // how close counts as on a ring
constexpr double kClickSlop = 3;        // pixels before a press becomes a drag

// Colours in linear light (the shaders convert to sRGB at the end).
double lin(double srgb) { return std::pow(srgb, 2.2); }
const Vec3 kBackground{0.16, 0.16, 0.18};  // sRGB, the clear colour
const Vec3 kPaper{0.97, 0.96, 0.93};       // sRGB, the ink style's page
const Vec3 kPaperLine{0.84, 0.84, 0.86};   // sRGB, its floor grid
const Vec3 kBluePaper{1, 1, 1};            // sRGB, the blue style's page: plain white to print on
// The blue style's floor grid: a faint tint of the blue, lighter than the figure's lines.
const Vec3 kBlueGridLine = Vec3{1, 1, 1} + (kNonPhotoBlue - Vec3{1, 1, 1}) * 0.45;
constexpr int kShadowSize = 2048;
const Vec3 kGround{lin(0.24), lin(0.24), lin(0.26)};
const Vec3 kGridLine{lin(0.34), lin(0.34), lin(0.37)};
const Vec3 kWood{lin(0.80), lin(0.64), lin(0.47)};
const Vec3 kAccent{lin(0.98), lin(0.62), lin(0.30)};

// Overlay colours (straight sRGB with alpha: overlays are drawn after the scene).
struct Rgba { float r, g, b, a; };
constexpr Rgba kMask{0, 0, 0, 0.5f};
constexpr Rgba kFrameLine{1, 1, 1, 0.75f};
constexpr Rgba kGuideLine{1, 1, 1, 0.35f};
constexpr Rgba kTransferLine{0.30f, 0.65f, 1.0f, 0.75f};   // a mid blue: reads on dark and on paper
constexpr Rgba kHorizon{0.45f, 0.85f, 1.0f, 0.9f};
constexpr Rgba kVanish{1.0f, 0.85f, 0.3f, 0.95f};
constexpr Rgba kRuler{0.95f, 0.95f, 0.95f, 0.9f};
constexpr Rgba kLandmark{0.55f, 0.9f, 0.6f, 0.7f};
constexpr Rgba kMeasure{1.0f, 0.45f, 0.75f, 1.0f};

// Ribbons and quads in NDC for the overlay program: x, y, r, g, b, a per vertex.
struct OverlayBuilder {
    std::vector<float>& v;
    double w, h;   // view size in pixels

    void put(double x, double y, Rgba c) { v.insert(v.end(), {float(x), float(y), c.r, c.g, c.b, c.a}); }
    void quad(double x0, double y0, double x1, double y1, Rgba c) {
        put(x0, y0, c); put(x1, y0, c); put(x1, y1, c);
        put(x0, y0, c); put(x1, y1, c); put(x0, y1, c);
    }
    // A line between two NDC points, half_px pixels each side.
    void line(Vec3 a, Vec3 b, double half_px, Rgba c) {
        const double sx = (b.x - a.x) * w, sy = (b.y - a.y) * h;
        const double len = std::hypot(sx, sy);
        if (len < 1e-9) return;
        const double nx = -sy / len * half_px * 2 / w, ny = sx / len * half_px * 2 / h;
        put(a.x - nx, a.y - ny, c); put(a.x + nx, a.y + ny, c); put(b.x + nx, b.y + ny, c);
        put(a.x - nx, a.y - ny, c); put(b.x + nx, b.y + ny, c); put(b.x - nx, b.y - ny, c);
    }
    void rect_outline(const Rect& r, double half_px, Rgba c) {
        line({r.x0, r.y0, 0}, {r.x1, r.y0, 0}, half_px, c);
        line({r.x1, r.y0, 0}, {r.x1, r.y1, 0}, half_px, c);
        line({r.x1, r.y1, 0}, {r.x0, r.y1, 0}, half_px, c);
        line({r.x0, r.y1, 0}, {r.x0, r.y0, 0}, half_px, c);
    }
    // A square marker of `px` pixels around an NDC point.
    void marker(Vec3 p, double px, Rgba c) {
        const double dx = px * 2 / w, dy = px * 2 / h;
        quad(p.x - dx, p.y - dy, p.x + dx, p.y + dy, c);
    }
};

// The drawing-transfer grid over `r` (NDC) of a w x h pixel image.
void add_transfer_grid(OverlayBuilder& ob, const Rect& r, int across, bool diagonals, double half_px, Rgba c) {
    const double fw = (r.x1 - r.x0) * ob.w, fh = (r.y1 - r.y0) * ob.h;   // pixels (x2, cancels)
    const TransferGrid g = transfer_grid(across, fw / fh);
    auto X = [&](double u) { return r.x0 + (r.x1 - r.x0) * u; };
    auto Y = [&](double v) { return r.y1 - (r.y1 - r.y0) * v; };   // v runs down from the top
    for (double u : g.xs) ob.line({X(u), r.y0, 0}, {X(u), r.y1, 0}, half_px, c);
    for (double v : g.ys) ob.line({r.x0, Y(v), 0}, {r.x1, Y(v), 0}, half_px, c);
    if (diagonals)
        for (std::size_t j = 1; j < g.ys.size(); ++j)
            for (std::size_t i = 1; i < g.xs.size(); ++i) {
                const Vec3 a{X(g.xs[i - 1]), Y(g.ys[j - 1]), 0}, b{X(g.xs[i]), Y(g.ys[j]), 0};
                ob.line(a, b, half_px * 0.6, Rgba{c.r, c.g, c.b, c.a * 0.6f});
                ob.line({a.x, b.y, 0}, {b.x, a.y, 0}, half_px * 0.6, Rgba{c.r, c.g, c.b, c.a * 0.6f});
            }
}

// Projected, and in front of the camera?
bool visible(const Camera& cam, double aspect, const Vec3& world, Vec3& ndc) {
    if (!cam.ortho() && dot(world - cam.eye(), cam.forward()) < 0.05) return false;
    ndc = cam.project(aspect, world);
    return true;
}

std::string resource_text(const std::string& name) {
    auto bytes = Gio::Resource::lookup_data_global(kShaderPath + name);
    gsize size = 0;
    auto* data = static_cast<const char*>(bytes->get_data(size));
    return {data, size};
}

unsigned compile(GLenum type, const std::string& name) {
    const std::string src = resource_text(name);
    const unsigned s = glCreateShader(type);
    const char* p = src.c_str();
    glShaderSource(s, 1, &p, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        g_warning("Mannequin: shader %s failed to compile: %s", name.c_str(), log);
    }
    return s;
}

unsigned link(const std::string& vert, const std::string& frag, std::initializer_list<const char*> attribs) {
    const unsigned vs = compile(GL_VERTEX_SHADER, vert), fs = compile(GL_FRAGMENT_SHADER, frag);
    const unsigned prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    int loc = 0;
    for (const char* a : attribs) glBindAttribLocation(prog, loc++, a);
    glLinkProgram(prog);
    GLint ok = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetProgramInfoLog(prog, sizeof log, nullptr, log);
        g_warning("Mannequin: shader program %s failed to link: %s", vert.c_str(), log);
    }
    glDeleteShader(vs);
    glDeleteShader(fs);
    return prog;
}

void uniform3(unsigned prog, const char* name, const Vec3& v) {
    glUniform3f(glGetUniformLocation(prog, name), float(v.x), float(v.y), float(v.z));
}

bool has(Gdk::ModifierType state, Gdk::ModifierType bit) { return (state & bit) == bit; }

double step_lens(double f, bool up) {
    double next = f;
    if (up) { for (double l : kLenses) if (l > f + 0.5) { next = l; break; } }
    else    { for (double l : kLenses) if (l < f - 0.5) next = l; }
    return next;
}

// Two unit vectors spanning the plane perpendicular to a.
std::array<Vec3, 2> plane_basis(const Vec3& a) {
    const Vec3 n = normalize(a);
    const Vec3 u = normalize(cross(n, std::fabs(n.y) < 0.9 ? Vec3{0, 1, 0} : Vec3{1, 0, 0}));
    return {u, cross(n, u)};
}

bool is_hand(int j) {
    return j == int(J::WristL) || j == int(J::ThumbL) || j == int(J::WristR) || j == int(J::ThumbR);
}
bool is_foot(int j) {
    return j == int(J::AnkleL) || j == int(J::ToeL) || j == int(J::AnkleR) || j == int(J::ToeR);
}
Limb limb_for(int j) {
    if (j == int(J::WristL) || j == int(J::ThumbL)) return Limb::ArmL;
    if (j == int(J::WristR) || j == int(J::ThumbR)) return Limb::ArmR;
    if (j == int(J::AnkleL) || j == int(J::ToeL)) return Limb::LegL;
    return Limb::LegR;
}

// Ray against the plane through p with normal n; false if parallel or behind.
bool hit_plane(const Ray& r, const Vec3& p, const Vec3& n, Vec3& out) {
    const double d = dot(r.dir, n);
    if (std::fabs(d) < 1e-9) return false;
    const double t = dot(p - r.origin, n) / d;
    if (t <= 0) return false;
    out = r.origin + r.dir * t;
    return true;
}

bool same_body(const BodyParams& a, const BodyParams& b) {
    return a.stature_cm == b.stature_cm && a.heads == b.heads && a.age == b.age && a.build == b.build &&
           a.mass == b.mass && a.legs == b.legs && a.arms == b.arms && a.neck == b.neck &&
           a.shoulders == b.shoulders && a.hips == b.hips;
}

}  // namespace

Viewport::Viewport() {
    // GLES 3.0 shaders run on every target (desktop GL drivers serve GLES too).
    // The C call: gtkmm only wraps set_allowed_apis from 4.12.
#if GTK_CHECK_VERSION(4, 12, 0)
    gtk_gl_area_set_allowed_apis(gobj(), GDK_GL_API_GLES);
#else
    gtk_gl_area_set_use_es(gobj(), TRUE);
#endif
    set_required_version(3, 0);
    set_has_depth_buffer(true);
    set_focusable(true);

    startup_mark("viewport: GL area");
    const Scene defaults = default_scene();
    startup_mark("viewport: default scene");
    m_lights = defaults.lights;
    m_ambient = defaults.ambient;
    m_look.style = defaults.style;
    m_look.line_weight = defaults.line_weight;
    m_look.line_color = defaults.line_color;
    m_look.tones = defaults.tones;
    m_camera.pitch_deg = 4;
    m_figure = defaults.figures.front();
    rebuild_mesh();
    startup_mark("viewport: mesh built");
    frame_figure();
    startup_mark("viewport: framed");
    setup_controllers();
}

// ── Figure, selection ───────────────────────────────────────────────────────

void Viewport::set_figure(const Figure& f) {
    const bool body_changed = !same_body(f.body, m_figure.body);
    m_figure = f;
    if (body_changed) rebuild_mesh();
    queue_render();
}

void Viewport::rebuild_mesh() {
    m_skeleton = build_rest_skeleton(m_figure.body);
    m_mesh = build_mannequin_mesh(m_skeleton, m_figure.body);
    m_box_mesh = build_box_mesh(m_mesh);
    m_mesh_dirty = true;
}

void Viewport::set_selected(int joint) {
    m_selected = joint >= 0 && joint < kJointCount ? joint : -1;
    m_hover_ring = -1;
    queue_render();
}

void Viewport::select(int joint) {
    const int before = m_selected;
    set_selected(joint);
    if (m_selected != before) m_selection_changed.emit(m_selected);
}

// ── Camera ──────────────────────────────────────────────────────────────────

void Viewport::frame_figure() {
    // Keep the direction; fit the whole posed figure inside the frame guide.
    if (get_width() <= 1) {   // not shown yet: a front view sized for a typical window
        Camera c = m_camera;
        frame_all(c, m_skeleton, m_mesh, m_figure.pose, m_figure.placement, 1.4);
        m_camera = c;
    } else {
        const Rect r = guide_rect();
        frame_all(m_camera, m_skeleton, m_mesh, m_figure.pose, m_figure.placement, aspect(), &r);
    }
    m_framed = true;
    queue_render();
}

void Viewport::set_camera(const Camera& c) {
    const double before = m_camera.focal_mm;
    m_camera = c;
    if (m_camera.focal_mm != before) m_focal_changed.emit(m_camera.focal_mm);
    queue_render();
}

void Viewport::frame_shot(ShotSize size, ShotHeight height, ShotFacing facing, bool dutch) {
    Camera c = m_camera.ortho() ? m_perspective : m_camera;
    if (m_camera.ortho()) c.focal_mm = m_camera.focal_mm;
    const Rect r = guide_rect();
    mannequin::frame_shot(c, m_skeleton, m_mesh, m_figure.pose, m_figure.placement, size, height, facing, dutch, aspect(), &r);
    set_camera(c);
}

void Viewport::view_ortho(OrthoView v) {
    if (!m_camera.ortho()) m_perspective = m_camera;
    Camera c = m_camera;
    const Rect r = guide_rect();
    frame_ortho(c, m_skeleton, m_mesh, m_figure.pose, m_figure.placement, v, aspect(), &r);
    set_camera(c);
}

void Viewport::view_perspective() {
    if (!m_camera.ortho()) return;
    set_camera(m_perspective);
}

void Viewport::set_overlays(const Overlays& o) {
    m_overlays = o;
    queue_render();
}

Rect Viewport::guide_rect() const { return frame_rect(aspect(), m_overlays.frame_ratio); }

void Viewport::set_measuring(bool on) {
    if (on == m_measuring) return;
    m_measuring = on;
    m_measure_points.clear();
    if (on) select(-1);
    m_measuring_changed.emit(on);
    m_measured.emit(on ? "Measure: click two points" : "");
    queue_render();
}

void Viewport::measure_click(double x, double y) {
    // On the body if the click hits it, otherwise on the floor.
    const Ray r = ray_at(x, y);
    const Hit hit = mannequin::pick(m_skeleton, m_mesh, m_figure.pose, m_figure.placement, r);
    Vec3 p;
    if (hit.joint >= 0) p = hit.point;
    else if (!hit_plane(r, {0, 0, 0}, {0, 1, 0}, p)) return;
    if (m_measure_points.size() >= 2) m_measure_points.clear();
    m_measure_points.push_back(p);
    if (m_measure_points.size() == 2) {
        const double H = m_skeleton.landmarks.crown - m_skeleton.landmarks.chin;
        const Measurement me = mannequin::measure(m_measure_points[0], m_measure_points[1], H);
        m_measured.emit(std::format("{:.1f} cm, {:.2f} heads, {:.0f}° from level", me.metres * 100, me.heads, me.angle_deg));
    } else {
        m_measured.emit("Measure: click the second point");
    }
    queue_render();
}

void Viewport::set_focal(double mm, bool keep_subject_size) {
    const double before = m_camera.focal_mm;
    m_camera.set_focal(mm, keep_subject_size);
    if (m_camera.focal_mm != before) m_focal_changed.emit(m_camera.focal_mm);
    queue_render();
}

double Viewport::aspect() const { return double(std::max(1, get_width())) / std::max(1, get_height()); }

Vec3 Viewport::to_ndc(double x, double y) const {
    return {2 * x / std::max(1, get_width()) - 1, 1 - 2 * y / std::max(1, get_height()), 0};
}

std::array<double, 2> Viewport::to_pixels(const Vec3& world) const {
    const Vec3 n = m_camera.project(aspect(), world);
    return {(n.x + 1) * 0.5 * get_width(), (1 - n.y) * 0.5 * get_height()};
}

Ray Viewport::ray_at(double x, double y) const {
    const Vec3 n = to_ndc(x, y);
    return m_camera.ray(aspect(), n.x, n.y);
}

double Viewport::metres_per_pixel() const { return m_camera.metres_per_pixel(m_camera.target, get_height()); }

double Viewport::metres_per_pixel_at(const Vec3& world) const { return m_camera.metres_per_pixel(world, get_height()); }

// ── Rings ───────────────────────────────────────────────────────────────────

std::vector<Viewport::Ring> Viewport::rings() const {
    std::vector<Ring> out;
    if (m_selected < 0) return out;
    const J j = static_cast<J>(m_selected);
    const WorldPose w = forward_kinematics(m_skeleton, m_figure.pose);
    const Vec3 centre = m_figure.placement.to_world(w.pos(j));
    const double r = metres_per_pixel_at(centre) * kRingPixels;
    const auto axes = joint_axes(w, j);
    const Limits& lim = m_skeleton[j].limits;
    const bool root = m_skeleton[j].parent < 0;
    const bool free[3] = {root || lim.min.x != lim.max.x, root || lim.min.y != lim.max.y, root || lim.min.z != lim.max.z};
    const float colors[3][3] = {{0.92f, 0.32f, 0.30f}, {0.40f, 0.85f, 0.40f}, {0.35f, 0.58f, 1.0f}};
    for (int a = 0; a < 3; ++a)
        if (free[a])
            out.push_back({axes[a], m_figure.placement.rotation().rotate(axes[a]), r,
                           {colors[a][0], colors[a][1], colors[a][2]}});
    // The view ring: about the line of sight, a little bigger. Not on a hinge.
    if (!m_skeleton[j].hinge) {
        const Vec3 view = -m_camera.forward();
        out.push_back({m_figure.placement.dir_to_figure(view), view, r * 1.25, {0.92f, 0.92f, 0.92f}});
    }
    return out;
}

int Viewport::ring_at(double x, double y) const {
    if (m_selected < 0) return -1;
    const WorldPose w = forward_kinematics(m_skeleton, m_figure.pose);
    const Vec3 centre = m_figure.placement.to_world(w.pos(static_cast<J>(m_selected)));
    const auto rs = rings();
    int best = -1;
    double best_d = kRingGrabPixels;
    for (int i = 0; i < int(rs.size()); ++i) {
        const auto [u, v] = plane_basis(rs[i].axis_world);
        std::array<double, 2> prev{};
        for (int k = 0; k <= 64; ++k) {
            const double th = 2 * kPi * k / 64;
            const auto p = to_pixels(centre + (u * std::cos(th) + v * std::sin(th)) * rs[i].radius);
            if (k > 0) {
                // Distance from the pointer to the segment prev..p.
                const double sx = p[0] - prev[0], sy = p[1] - prev[1];
                const double len2 = sx * sx + sy * sy;
                double t = len2 > 0 ? ((x - prev[0]) * sx + (y - prev[1]) * sy) / len2 : 0;
                t = std::clamp(t, 0.0, 1.0);
                const double d = std::hypot(x - (prev[0] + t * sx), y - (prev[1] + t * sy));
                if (d < best_d) { best_d = d; best = i; }
            }
            prev = p;
        }
    }
    return best;
}

double Viewport::screen_angle(double x, double y) const {
    const WorldPose w = forward_kinematics(m_skeleton, m_drag_figure.pose);
    const auto c = to_pixels(m_drag_figure.placement.to_world(w.pos(static_cast<J>(m_drag_joint))));
    return std::atan2(-(y - c[1]), x - c[0]);   // counter-clockwise on screen is positive
}

// ── Lights and look ─────────────────────────────────────────────────────────

void Viewport::set_lights(const std::vector<Light>& lights, double ambient) {
    m_lights.assign(lights.begin(), lights.begin() + std::min<std::size_t>(lights.size(), kMaxLights));
    m_ambient = ambient;
    queue_render();
}

void Viewport::set_look(const Look& look) {
    m_look = look;
    m_look.tones = std::clamp(m_look.tones, 2, 4);
    queue_render();
}

void Viewport::set_show_lights(bool on) {
    m_show_lights = on;
    queue_render();
}

Vec3 Viewport::light_target() const { return light_center(m_figure, stature()); }

// A light handle's place on screen (NDC). A light outside the view is shown
// at the view's edge, on the line from the figure toward it.
bool Viewport::light_handle(int i, Vec3& ndc) const {
    Vec3 aim, p;
    const bool aim_ok = visible(m_camera, aspect(), light_target(), aim);
    if (!visible(m_camera, aspect(), m_lights[i].position, p)) {
        if (!aim_ok) return false;
        // Behind the camera: aim away from the figure along the light's side.
        const Vec3 d = m_lights[i].position - light_target();
        const Vec3 r = m_camera.right(), u = m_camera.up();
        p = aim + Vec3{dot(d, r), dot(d, u), 0} * 10.0;
    }
    constexpr double kEdge = 0.95;
    const double m = std::max(std::fabs(p.x), std::fabs(p.y));
    if (m > kEdge) {
        const Vec3 from = aim_ok ? aim : Vec3{};
        const Vec3 d = p - from;
        double t = 1;
        if (std::fabs(d.x) > 1e-9) t = std::min(t, ((d.x > 0 ? kEdge : -kEdge) - from.x) / d.x);
        if (std::fabs(d.y) > 1e-9) t = std::min(t, ((d.y > 0 ? kEdge : -kEdge) - from.y) / d.y);
        p = from + d * std::max(t, 0.0);
    }
    ndc = p;
    return true;
}

int Viewport::light_at(double x, double y) const {
    if (!m_show_lights) return -1;
    int best = -1;
    double best_d = 14;   // pixels
    const double w = std::max(1, get_width()), h = std::max(1, get_height());
    for (int i = 0; i < int(m_lights.size()); ++i) {
        Vec3 ndc;
        if (!light_handle(i, ndc)) continue;
        const double d = std::hypot((ndc.x + 1) * 0.5 * w - x, (1 - ndc.y) * 0.5 * h - y);
        if (d < best_d) best_d = d, best = i;
    }
    return best;
}

// ── Pose drags ──────────────────────────────────────────────────────────────

void Viewport::setup_pose_drag(Gtk::GestureDrag& drag, double x, double y) {
    const bool shift = has(drag.get_current_event_state(), Gdk::ModifierType::SHIFT_MASK);
    m_drag_figure = m_figure;
    m_drag_x = x;
    m_drag_y = y;
    m_moved = false;
    m_drag_total = 0;

    // A light handle wins over everything; then a ring of the selected joint.
    if (const int light = light_at(x, y); light >= 0) {
        m_pose_drag = PoseDrag::Light;
        m_drag_light = light;
        m_drag_light_start = light_angles(light_target(), m_figure.placement.heading_deg, m_lights[light].position);
        return;
    }
    if (const int ring = ring_at(x, y); ring >= 0) {
        m_pose_drag = PoseDrag::Ring;
        m_drag_joint = m_selected;
        m_drag_axis = rings()[ring].axis_figure;
        m_drag_angle = screen_angle(x, y);
        return;
    }

    const Hit hit = mannequin::pick(m_skeleton, m_mesh, m_figure.pose, m_figure.placement, ray_at(x, y));
    if (hit.joint < 0) {
        m_pose_drag = PoseDrag::Click;   // empty space: a click clears the selection
        return;
    }
    select(hit.joint);
    m_drag_joint = hit.joint;
    m_drag_grab_world = hit.point;
    const WorldPose w = forward_kinematics(m_skeleton, m_figure.pose);

    if (is_hand(hit.joint) || is_foot(hit.joint)) {
        m_pose_drag = PoseDrag::IK;
        m_drag_limb = limb_for(hit.joint);
        const LimbJoints lj = limb_joints(m_drag_limb);
        m_drag_end_world = m_figure.placement.to_world(w.pos(lj.end));
        // Keep the elbow or knee bending the way it already does.
        const Vec3 a = w.pos(lj.root), mid = w.pos(lj.mid), e = w.pos(lj.end);
        const Vec3 dir = normalize(e - a);
        const Vec3 off = (mid - a) - dir * dot(mid - a, dir);
        const double reach = length(m_skeleton[lj.mid].offset) + length(m_skeleton[lj.end].offset);
        m_drag_pole = length(off) > 0.01 * reach ? mid + normalize(off) * reach : default_pole(m_skeleton, w, m_drag_limb);
    } else if (hit.joint == int(J::Pelvis)) {
        m_pose_drag = shift ? PoseDrag::Lift : PoseDrag::Move;
    } else {
        m_pose_drag = PoseDrag::Swing;
        m_drag_axis = m_figure.placement.dir_to_figure(-m_camera.forward());
        m_drag_angle = screen_angle(x, y);
    }
}

void Viewport::pose_drag_update(double dx, double dy) {
    if (!m_moved && std::hypot(dx, dy) < kClickSlop) return;
    m_moved = true;
    const double x = m_drag_x + dx, y = m_drag_y + dy;

    switch (m_pose_drag) {
    case PoseDrag::Ring:
    case PoseDrag::Swing: {
        const double a = screen_angle(x, y);
        double step = a - m_drag_angle;
        if (step > kPi) step -= 2 * kPi;
        if (step < -kPi) step += 2 * kPi;
        m_drag_total += step;
        m_drag_angle = a;
        // Counter-clockwise on screen is a positive turn when the axis points at the viewer.
        const WorldPose w = forward_kinematics(m_skeleton, m_drag_figure.pose);
        const Vec3 centre = m_drag_figure.placement.to_world(w.pos(static_cast<J>(m_drag_joint)));
        const Vec3 axis_world = m_drag_figure.placement.rotation().rotate(m_drag_axis);
        const double sign = dot(axis_world, m_camera.eye() - centre) >= 0 ? 1 : -1;
        Pose p = m_drag_figure.pose;
        rotate_joint(m_skeleton, p, static_cast<J>(m_drag_joint), m_drag_axis, sign * m_drag_total);
        m_figure.pose = p;
        break;
    }
    case PoseDrag::IK: {
        Vec3 q;
        if (!hit_plane(ray_at(x, y), m_drag_grab_world, m_camera.forward(), q)) return;
        const Vec3 target_world = m_drag_end_world + (q - m_drag_grab_world);
        Pose p = m_drag_figure.pose;
        solve_two_bone(m_skeleton, p, m_drag_limb, m_figure.placement.to_figure(target_world), m_drag_pole);
        // A dragged foot keeps its angle to the floor; a dragged hand follows its forearm.
        const LimbJoints lj = limb_joints(m_drag_limb);
        if (m_drag_limb == Limb::ArmL || m_drag_limb == Limb::ArmR) p[lj.end] = m_drag_figure.pose[lj.end];
        m_figure.pose = p;
        break;
    }
    case PoseDrag::Move: {
        Vec3 q;
        if (!hit_plane(ray_at(x, y), m_drag_grab_world, {0, 1, 0}, q)) return;
        const Vec3 d = q - m_drag_grab_world;
        m_figure.placement.position = m_drag_figure.placement.position + Vec3{d.x, 0, d.z};
        break;
    }
    case PoseDrag::Lift: {
        Pose p = m_drag_figure.pose;
        p.root_offset.y += -dy * metres_per_pixel_at(m_drag_grab_world);
        keep_feet_planted(m_skeleton, p, m_drag_figure.pose);
        m_figure.pose = p;
        break;
    }
    case PoseDrag::Light: {
        // Drag sideways to swing round the figure, up and down to raise or lower.
        if (m_drag_light < 0 || m_drag_light >= int(m_lights.size())) return;
        LightAngles a = m_drag_light_start;
        a.azimuth_deg = std::remainder(a.azimuth_deg + dx * 0.4, 360.0);
        a.elevation_deg = std::clamp(a.elevation_deg - dy * 0.4, -80.0, 88.0);
        Vec3 pos = light_position(light_target(), m_figure.placement.heading_deg, a);
        pos.y = std::max(pos.y, 0.05);   // never under the floor
        m_lights[m_drag_light].position = pos;
        m_lights_edited.emit();
        queue_render();
        return;
    }
    case PoseDrag::Click:
    case PoseDrag::None: return;
    }
    m_edited.emit(false);
    queue_render();
}

void Viewport::pose_drag_end(double, double) {
    if (!m_moved) {
        if (m_pose_drag == PoseDrag::Click) select(-1);
    } else if (m_pose_drag != PoseDrag::Click && m_pose_drag != PoseDrag::None && m_pose_drag != PoseDrag::Light) {
        m_edited.emit(true);
    }
    m_pose_drag = PoseDrag::None;
    queue_render();
}

// ── Input ───────────────────────────────────────────────────────────────────

void Viewport::setup_controllers() {
    // Focus on any click, so the keys work.
    auto click = Gtk::GestureClick::create();
    click->set_button(0);
    click->signal_pressed().connect([this](int, double, double) { grab_focus(); });
    add_controller(click);

    auto drag = Gtk::GestureDrag::create();
    drag->set_button(0);
    drag->signal_drag_begin().connect([this, d = drag.get()](double x, double y) {
        const unsigned button = d->get_current_button();
        const auto mods = d->get_current_event_state();
        const bool alt = has(mods, Gdk::ModifierType::ALT_MASK);
        const bool shift = has(mods, Gdk::ModifierType::SHIFT_MASK);
        const bool ctrl = has(mods, Gdk::ModifierType::CONTROL_MASK);
        m_camera_drag = CameraDrag::None;
        m_pose_drag = PoseDrag::None;
        if (button == GDK_BUTTON_MIDDLE || (button == GDK_BUTTON_PRIMARY && alt)) {
            m_camera_drag = shift ? CameraDrag::Pan : ctrl ? CameraDrag::Dolly : CameraDrag::Orbit;
            m_drag_camera = m_camera;
        } else if (button == GDK_BUTTON_PRIMARY && m_measuring) {
            measure_click(x, y);
        } else if (button == GDK_BUTTON_PRIMARY) {
            setup_pose_drag(*d, x, y);
        } else {
            d->set_state(Gtk::EventSequenceState::DENIED);
            return;
        }
        d->set_state(Gtk::EventSequenceState::CLAIMED);
        queue_render();
    });
    drag->signal_drag_update().connect([this](double dx, double dy) {
        if (m_pose_drag != PoseDrag::None) {
            pose_drag_update(dx, dy);
            return;
        }
        if (m_camera_drag == CameraDrag::None) return;
        m_camera = m_drag_camera;
        switch (m_camera_drag) {
        case CameraDrag::Orbit: m_camera.orbit(-dx * 0.4, dy * 0.4); break;
        case CameraDrag::Pan: {
            const double k = m_drag_camera.metres_per_pixel(m_drag_camera.target, get_height());
            m_camera.pan(-dx * k, dy * k);
            break;
        }
        case CameraDrag::Dolly: m_camera.dolly(std::exp(dy * 0.006)); break;
        case CameraDrag::None: break;
        }
        queue_render();
    });
    drag->signal_drag_end().connect([this](double dx, double dy) {
        if (m_pose_drag != PoseDrag::None) pose_drag_end(dx, dy);
        m_camera_drag = CameraDrag::None;
    });
    add_controller(drag);

    auto motion = Gtk::EventControllerMotion::create();
    motion->signal_motion().connect([this](double x, double y) {
        if (m_pose_drag != PoseDrag::None) return;
        const int r = ring_at(x, y);
        if (r != m_hover_ring) {
            m_hover_ring = r;
            queue_render();
        }
    });
    add_controller(motion);

    auto scroll = Gtk::EventControllerScroll::create();
    scroll->set_flags(Gtk::EventControllerScroll::Flags::BOTH_AXES);
    scroll->signal_scroll().connect(
        [this, s = scroll.get()](double dx, double dy) {
            const auto mods = s->get_current_event_state();
            const bool shift = has(mods, Gdk::ModifierType::SHIFT_MASK);
            const bool ctrl = has(mods, Gdk::ModifierType::CONTROL_MASK);
            const bool wheel = gtk_event_controller_scroll_get_unit(s->gobj()) == GDK_SCROLL_UNIT_WHEEL;
            if (wheel) {
                if (ctrl) set_focal(step_lens(m_camera.focal_mm, dy < 0));   // Ctrl + wheel: the standard lenses
                else m_camera.dolly(std::pow(1.12, dy));
            } else if (ctrl) {
                m_camera.dolly(std::exp(dy * 0.01));
            } else if (shift) {
                const double k = metres_per_pixel();
                m_camera.pan(dx * k, -dy * k);
            } else {
                m_camera.orbit(-dx * 0.3, -dy * 0.3);
            }
            queue_render();
            return true;
        },
        false);
    add_controller(scroll);

    auto zoom = Gtk::GestureZoom::create();
    zoom->signal_begin().connect([this](Gdk::EventSequence*) { m_zoom_start_distance = m_camera.distance; });
    zoom->signal_scale_changed().connect([this](double scale) {
        if (scale <= 0) return;
        m_camera.distance = m_zoom_start_distance;
        m_camera.dolly(1.0 / scale);
        queue_render();
    });
    add_controller(zoom);

    auto keys = Gtk::EventControllerKey::create();
    keys->signal_key_pressed().connect(
        [this](guint key, guint, Gdk::ModifierType mods) {
            const bool shift = has(mods, Gdk::ModifierType::SHIFT_MASK);
            const bool ctrl = has(mods, Gdk::ModifierType::CONTROL_MASK);
            const bool alt = has(mods, Gdk::ModifierType::ALT_MASK);
            if (ctrl && !alt) {
                switch (key) {   // orthographic views
                case GDK_KEY_1: case GDK_KEY_KP_1: view_ortho(OrthoView::Front); return true;
                case GDK_KEY_2: case GDK_KEY_KP_2: view_ortho(OrthoView::Side); return true;
                case GDK_KEY_3: case GDK_KEY_KP_3: view_ortho(OrthoView::Back); return true;
                case GDK_KEY_4: case GDK_KEY_KP_4: view_ortho(OrthoView::Top); return true;
                case GDK_KEY_0: case GDK_KEY_KP_0: view_perspective(); return true;
                default: return false;
                }
            }
            if (ctrl || alt) return false;   // leave shortcuts to the window
            if (key >= GDK_KEY_F1 && key <= GDK_KEY_F7) {
                m_shot_size.emit(int(key - GDK_KEY_F1));
                return true;
            }
            if (key == GDK_KEY_s || key == GDK_KEY_S) {
                m_snapshot.emit();
                return true;
            }
            if (key == GDK_KEY_m || key == GDK_KEY_M) {
                set_measuring(!m_measuring);
                return true;
            }
            if (key == GDK_KEY_Escape && m_measuring) {
                set_measuring(false);
                return true;
            }
            if (key >= GDK_KEY_1 && key <= GDK_KEY_9) {
                m_preset.emit(int(key - GDK_KEY_1));
                return true;
            }
            if (key >= GDK_KEY_KP_1 && key <= GDK_KEY_KP_9) {
                m_preset.emit(int(key - GDK_KEY_KP_1));
                return true;
            }
            const double step = 5, k = metres_per_pixel() * 20;
            switch (key) {
            case GDK_KEY_Escape: select(-1); break;
            case GDK_KEY_Left:  shift ? m_camera.pan(-k, 0) : m_camera.orbit(step, 0); break;
            case GDK_KEY_Right: shift ? m_camera.pan(k, 0) : m_camera.orbit(-step, 0); break;
            case GDK_KEY_Up:    shift ? m_camera.pan(0, k) : m_camera.orbit(0, step); break;
            case GDK_KEY_Down:  shift ? m_camera.pan(0, -k) : m_camera.orbit(0, -step); break;
            case GDK_KEY_plus: case GDK_KEY_equal: case GDK_KEY_KP_Add: case GDK_KEY_Page_Up:
                m_camera.dolly(1 / 1.12); break;
            case GDK_KEY_minus: case GDK_KEY_KP_Subtract: case GDK_KEY_Page_Down:
                m_camera.dolly(1.12); break;
            case GDK_KEY_bracketleft: case GDK_KEY_braceleft:
                set_focal(step_lens(m_camera.focal_mm, false), shift); break;   // Shift: dolly zoom
            case GDK_KEY_bracketright: case GDK_KEY_braceright:
                set_focal(step_lens(m_camera.focal_mm, true), shift); break;
            case GDK_KEY_Home: case GDK_KEY_f: case GDK_KEY_F: frame_figure(); break;
            default: return false;
            }
            queue_render();
            return true;
        },
        false);
    add_controller(keys);
}

// ── GL ──────────────────────────────────────────────────────────────────────

void Viewport::on_realize() {
    startup_mark("viewport: realize");
    Gtk::GLArea::on_realize();
    make_current();
    startup_mark("viewport: GL context");
    if (has_error()) return;

    m_body_program = link("body.vert", "body.frag", {"a_pos", "a_normal", "a_joints", "a_weights", "a_pick"});
    m_floor_program = link("floor.vert", "floor.frag", {"a_xz"});
    m_overlay_program = link("overlay.vert", "overlay.frag", {"a_ndc", "a_color"});
    startup_mark("viewport: shaders (body, floor, overlay)");
    m_shadow_program = link("body.vert", "shadow.frag", {"a_pos", "a_normal", "a_joints", "a_weights", "a_pick"});
    m_ink_program = link("ink.vert", "ink.frag", {});
    glGenVertexArrays(1, &m_ink_vao);
    startup_mark("viewport: shaders (shadow, ink)");

    // The key light's shadow map: a depth texture compared in the shader.
    glGenTextures(1, &m_shadow_tex);
    glBindTexture(GL_TEXTURE_2D, m_shadow_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kShadowSize, kShadowSize, 0, GL_DEPTH_COMPONENT,
                 GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glGenFramebuffers(1, &m_shadow_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, m_shadow_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, m_shadow_tex, 0);
    const GLenum none = GL_NONE;
    glDrawBuffers(1, &none);
    glReadBuffer(GL_NONE);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        glDeleteFramebuffers(1, &m_shadow_fbo);
        m_shadow_fbo = 0;   // no shadows, everything else still draws
    }
    attach_buffers();
    startup_mark("viewport: shadow map");

    glGenVertexArrays(1, &m_body_vao);
    glGenBuffers(1, &m_body_vbo);
    glGenBuffers(1, &m_body_ibo);
    glGenVertexArrays(1, &m_box_vao);
    glGenBuffers(1, &m_box_vbo);
    glGenBuffers(1, &m_box_ibo);

    // The floor: one big quad, the grid is drawn in its shader.
    const float quad[] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
    glGenVertexArrays(1, &m_floor_vao);
    glGenBuffers(1, &m_floor_vbo);
    glBindVertexArray(m_floor_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_floor_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof quad, quad, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);

    // Overlays: rebuilt every frame (a few thousand vertices at most).
    glGenVertexArrays(1, &m_overlay_vao);
    glGenBuffers(1, &m_overlay_vbo);
    glBindVertexArray(m_overlay_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_overlay_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(2 * sizeof(float)));
    glBindVertexArray(0);
    m_mesh_dirty = true;
}

void Viewport::on_unrealize() {
    make_current();
    if (!has_error()) {
        const unsigned buffers[] = {m_body_vbo, m_body_ibo, m_box_vbo, m_box_ibo, m_floor_vbo, m_overlay_vbo};
        glDeleteBuffers(6, buffers);
        const unsigned arrays[] = {m_body_vao, m_box_vao, m_floor_vao, m_overlay_vao};
        glDeleteVertexArrays(4, arrays);
        glDeleteProgram(m_body_program);
        glDeleteProgram(m_floor_program);
        glDeleteProgram(m_overlay_program);
        glDeleteProgram(m_shadow_program);
        glDeleteProgram(m_ink_program);
        glDeleteVertexArrays(1, &m_ink_vao);
        glDeleteFramebuffers(1, &m_shadow_fbo);
        glDeleteTextures(1, &m_shadow_tex);
        glDeleteFramebuffers(1, &m_ink_fbo);
        const unsigned tex[] = {m_ink_color, m_ink_normal, m_ink_depth};
        glDeleteTextures(3, tex);
    }
    m_shadow_program = m_ink_program = m_ink_vao = m_shadow_fbo = m_shadow_tex = 0;
    m_ink_fbo = m_ink_color = m_ink_normal = m_ink_depth = 0;
    m_ink_w = m_ink_h = 0;
    m_body_vbo = m_body_ibo = m_box_vbo = m_box_ibo = m_floor_vbo = m_overlay_vbo = 0;
    m_body_vao = m_box_vao = m_floor_vao = m_overlay_vao = 0;
    m_body_program = m_floor_program = m_overlay_program = 0;
    Gtk::GLArea::on_unrealize();
}

void Viewport::upload(unsigned vao, unsigned vbo, unsigned ibo, const Mesh& mesh) {
    // Interleaved: position 3, normal 3, joints 2, weights 2, pick 1.
    constexpr int kFloats = 11;
    std::vector<float> v;
    v.reserve(mesh.vertices.size() * kFloats);
    for (const MeshVertex& mv : mesh.vertices) {
        v.insert(v.end(), {float(mv.position.x), float(mv.position.y), float(mv.position.z),
                           float(mv.normal.x), float(mv.normal.y), float(mv.normal.z),
                           float(mv.joint[0]), float(mv.joint[1]), float(mv.weight[0]), float(mv.weight[1]),
                           float(mv.pick)});
    }
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(v.size() * sizeof(float)), v.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ibo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(mesh.indices.size() * sizeof(std::uint32_t)), mesh.indices.data(),
                 GL_STATIC_DRAW);
    const GLsizei stride = kFloats * sizeof(float);
    const int sizes[] = {3, 3, 2, 2, 1};
    std::size_t offset = 0;
    for (int a = 0; a < 5; ++a) {
        glEnableVertexAttribArray(a);
        glVertexAttribPointer(a, sizes[a], GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(offset * sizeof(float)));
        offset += sizes[a];
    }
    glBindVertexArray(0);
}

void Viewport::upload_mesh() {
    upload(m_body_vao, m_body_vbo, m_body_ibo, m_mesh);
    upload(m_box_vao, m_box_vbo, m_box_ibo, m_box_mesh);
    m_index_count = int(m_mesh.indices.size());
    m_box_index_count = int(m_box_mesh.indices.size());
    m_mesh_dirty = false;
}

void Viewport::draw_scene(const Mat4& view_proj, const Vec3& eye) {
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    // Body (or its boxes).
    const WorldPose wp = forward_kinematics(m_skeleton, m_figure.pose);
    const auto bones = skinning_matrices(m_skeleton, wp);
    const Mat4 model = m_figure.placement.matrix();
    glUseProgram(m_body_program);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_view_proj"), 1, GL_FALSE, view_proj.m);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_model"), 1, GL_FALSE, model.m);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_bones[0]"), kJointCount, GL_FALSE, bones[0].m);
    uniform3(m_body_program, "u_eye", eye);
    {
        float pos[3 * kMaxLights] = {}, color[3 * kMaxLights] = {}, soft[kMaxLights] = {};
        const int n = int(m_lights.size());
        for (int i = 0; i < n; ++i) {
            const Light& l = m_lights[i];
            const Vec3 c = l.on ? l.color * l.intensity : Vec3{};
            pos[3 * i] = float(l.position.x), pos[3 * i + 1] = float(l.position.y), pos[3 * i + 2] = float(l.position.z);
            color[3 * i] = float(c.x), color[3 * i + 1] = float(c.y), color[3 * i + 2] = float(c.z);
            soft[i] = float(l.softness);
        }
        glUniform1i(glGetUniformLocation(m_body_program, "u_light_count"), n);
        glUniform3fv(glGetUniformLocation(m_body_program, "u_light_pos[0]"), kMaxLights, pos);
        glUniform3fv(glGetUniformLocation(m_body_program, "u_light_color[0]"), kMaxLights, color);
        glUniform1fv(glGetUniformLocation(m_body_program, "u_light_soft[0]"), kMaxLights, soft);
    }
    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, m_shadow_tex);
    glUniform1i(glGetUniformLocation(m_body_program, "u_shadow"), 3);
    glUniform1i(glGetUniformLocation(m_body_program, "u_shadow_light"), m_shadow_light);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_shadow_mat"), 1, GL_FALSE, m_shadow_mat.m);
    glUniform1f(glGetUniformLocation(m_body_program, "u_shadow_texel"), 1.0f / kShadowSize);
    glUniform1f(glGetUniformLocation(m_body_program, "u_ambient"), float(m_ambient));
    glUniform1i(glGetUniformLocation(m_body_program, "u_style"), int(m_look.style));
    glUniform1i(glGetUniformLocation(m_body_program, "u_tones"), m_look.tones);
    uniform3(m_body_program, "u_paper", {lin(kPaper.x), lin(kPaper.y), lin(kPaper.z)});
    uniform3(m_body_program, "u_base", kWood);
    uniform3(m_body_program, "u_accent", kAccent);
    uniform3(m_body_program, "u_blue", kNonPhotoBlue);
    glUniform1f(glGetUniformLocation(m_body_program, "u_selected"), m_offscreen ? -1.0f : float(m_selected));
    if (m_overlays.boxes) {
        glBindVertexArray(m_box_vao);
        glDrawElements(GL_TRIANGLES, m_box_index_count, GL_UNSIGNED_INT, nullptr);
    } else {
        glBindVertexArray(m_body_vao);
        glDrawElements(GL_TRIANGLES, m_index_count, GL_UNSIGNED_INT, nullptr);
    }

    if (m_transparent) {   // a transparent export: the figure alone
        glBindVertexArray(0);
        glUseProgram(0);
        return;
    }
    // Floor (both sides visible: the camera may dip below it, and then it is
    // nearly clear so the figure shows through from underneath).
    const bool blue = m_look.style == Style::Blue;
    const bool ink_page = m_look.style == Style::Ink || blue;
    const Vec3 page = blue ? kBluePaper : kPaper, page_line = blue ? kBlueGridLine : kPaperLine;
    const Vec3 ground = ink_page ? Vec3{lin(page.x), lin(page.y), lin(page.z)} : kGround;
    const Vec3 grid_line = ink_page ? Vec3{lin(page_line.x), lin(page_line.y), lin(page_line.z)} : kGridLine;
    const Vec3 back = ink_page ? page : kBackground;
    const bool below = eye.y < 0;
    glDisable(GL_CULL_FACE);
    if (below) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
    }
    glEnable(GL_POLYGON_OFFSET_FILL);   // the soles sit exactly on y = 0: keep them in front
    glPolygonOffset(1.0f, 1.0f);
    glUseProgram(m_floor_program);
    glUniformMatrix4fv(glGetUniformLocation(m_floor_program, "u_view_proj"), 1, GL_FALSE, view_proj.m);
    glUniform1f(glGetUniformLocation(m_floor_program, "u_size"), 40.0f);
    uniform3(m_floor_program, "u_eye", eye);
    uniform3(m_floor_program, "u_ground", ground);
    uniform3(m_floor_program, "u_line", m_overlays.grid ? grid_line : ground);
    uniform3(m_floor_program, "u_background", {lin(back.x), lin(back.y), lin(back.z)});
    glUniform1f(glGetUniformLocation(m_floor_program, "u_alpha"), below ? 0.15f : 1.0f);
    {
        // The key's shadow on the floor, as dark as the key is strong against the rest.
        const bool on = m_shadow_light >= 0 && m_lights[m_shadow_light].position.y > 0;
        double rest = m_ambient;
        for (const Light& l : m_lights)
            if (l.on) rest += l.intensity;
        const double key = on ? m_lights[m_shadow_light].intensity : 0;
        glUniform1i(glGetUniformLocation(m_floor_program, "u_shadow_on"), on ? 1 : 0);
        glUniform1i(glGetUniformLocation(m_floor_program, "u_shadow"), 3);
        glUniformMatrix4fv(glGetUniformLocation(m_floor_program, "u_shadow_mat"), 1, GL_FALSE, m_shadow_mat.m);
        glUniform1f(glGetUniformLocation(m_floor_program, "u_shadow_texel"), 1.0f / kShadowSize);
        glUniform1f(glGetUniformLocation(m_floor_program, "u_shadow_soft"), on ? float(m_lights[m_shadow_light].softness) : 0.f);
        const double strength = std::clamp(0.7 * key / std::max(rest, 1e-6), 0.0, 0.6);
        // In blue the shadow is a pale tint of the blue, never grey, so it doesn't copy.
        const Vec3 shadow = blue ? Vec3{lin(kNonPhotoBlue.x), lin(kNonPhotoBlue.y), lin(kNonPhotoBlue.z)} : Vec3{};
        uniform3(m_floor_program, "u_shadow_color", shadow);
        glUniform1f(glGetUniformLocation(m_floor_program, "u_shadow_strength"), float(blue ? strength / 0.6 * 0.5 : strength));
    }
    glBindVertexArray(m_floor_vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glDisable(GL_POLYGON_OFFSET_FILL);
    if (below) {
        glDisable(GL_BLEND);
        glDepthMask(GL_TRUE);
    }
    glBindVertexArray(0);
    glUseProgram(0);
}

void Viewport::build_overlays(std::vector<float>& v, const WorldPose& wp) {
    const double a = aspect();
    OverlayBuilder ob{v, double(std::max(1, get_width())), double(std::max(1, get_height()))};
    const Placement& place = m_figure.placement;
    const Landmarks& L = m_skeleton.landmarks;
    const double H = L.crown - L.chin;
    auto line3 = [&](const Vec3& p, const Vec3& q, double half_px, Rgba c) {
        Vec3 np, nq;
        if (visible(m_camera, a, p, np) && visible(m_camera, a, q, nq)) ob.line(np, nq, half_px, c);
    };

    // Horizon: the vanishing line of the floor, at the camera's eye level.
    if (!m_camera.ortho()) {
        const Vec3 f = m_camera.forward();
        Vec3 h{f.x, 0, f.z};
        if (m_overlays.horizon && length(h) > 1e-3) {
            h = normalize(h);
            const Vec3 side = normalize(cross(h, {0, 1, 0}));
            const Vec3 e = m_camera.eye();
            const Vec3 p = m_camera.project(a, e + h * 1e5), q = m_camera.project(a, e + (h + side * 0.2) * 1e5);
            const Vec3 d = q - p;
            if (length(d) > 1e-9) {
                const Vec3 u = normalize(d);
                ob.line(p - u * 10, p + u * 10, 1.0, kHorizon);
            }
        }
        // Vanishing points of the floor grid's two directions.
        if (m_overlays.vanishing)
            for (Vec3 d : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 0, 1}, Vec3{0, 0, -1}})
                if (dot(d, f) > 0.02) {
                    const Vec3 n = m_camera.project(a, m_camera.eye() + d * 1e5);
                    if (std::fabs(n.x) < 4 && std::fabs(n.y) < 4) {
                        ob.marker(n, 5, kVanish);
                        // A few floor lines running into it.
                        for (int k = -3; k <= 3; ++k) {
                            const Vec3 across = d.x != 0 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
                            const Vec3 start = place.position + across * (0.5 * k) - d * 3.0;
                            Vec3 ns;
                            if (visible(m_camera, a, start, ns)) ob.line(ns, n, 0.6, {kVanish.r, kVanish.g, kVanish.b, 0.35f});
                        }
                    }
                }
    }

    // Head-unit ruler: beside the figure's right side, floor to crown, a tick per head.
    if (m_overlays.ruler) {
        const double x = -(0.5 * L.shoulder_width + 0.12 * L.crown);
        line3(place.to_world({x, 0, 0}), place.to_world({x, L.crown, 0}), 1.0, kRuler);
        for (int k = 0; k <= int(std::ceil(m_figure.body.heads)); ++k) {
            const double y = std::max(0.0, L.crown - k * H);
            line3(place.to_world({x - 0.04, y, 0}), place.to_world({x + 0.04, y, 0}), 1.0, kRuler);
        }
    }

    // Landmark levels across the figure (standing heights).
    if (m_overlays.landmarks) {
        const double half = 0.5 * L.shoulder_width + 0.08 * L.crown;
        for (const Level& lv : landmark_levels(m_skeleton))
            line3(place.to_world({-half, lv.height, 0}), place.to_world({half, lv.height, 0}), 0.8, kLandmark);
    }

    // Measure.
    for (const Vec3& p : m_measure_points) {
        Vec3 n;
        if (visible(m_camera, a, p, n)) ob.marker(n, 4, kMeasure);
    }
    if (m_measure_points.size() == 2) line3(m_measure_points[0], m_measure_points[1], 1.2, kMeasure);

    // Rotation rings of the selected joint.
    if (m_selected >= 0) {
        const Vec3 centre = place.to_world(wp.pos(static_cast<J>(m_selected)));
        const auto rs = rings();
        for (int i = 0; i < int(rs.size()); ++i) {
            const Ring& r = rs[i];
            const auto [u, b] = plane_basis(r.axis_world);
            const bool hot = i == m_hover_ring && m_pose_drag == PoseDrag::None;
            const Rgba c{r.color[0], r.color[1], r.color[2], hot ? 1.0f : 0.85f};
            constexpr int kSeg = 96;
            Vec3 prev = m_camera.project(a, centre + u * r.radius);
            for (int k = 1; k <= kSeg; ++k) {
                const double th = 2 * kPi * k / kSeg;
                const Vec3 cur = m_camera.project(a, centre + (u * std::cos(th) + b * std::sin(th)) * r.radius);
                ob.line(prev, cur, hot ? 2.5 : 1.4, c);
                prev = cur;
            }
        }
    }

    // Frame guide: darken outside the frame, then the frame, thirds and safe areas.
    const Rect fr = guide_rect();
    if (m_overlays.frame_ratio > 0) {
        ob.quad(-1, -1, 1, fr.y0, kMask);
        ob.quad(-1, fr.y1, 1, 1, kMask);
        ob.quad(-1, fr.y0, fr.x0, fr.y1, kMask);
        ob.quad(fr.x1, fr.y0, 1, fr.y1, kMask);
        ob.rect_outline(fr, 0.8, kFrameLine);
    }
    if (m_overlays.thirds)
        for (int k = 1; k <= 2; ++k) {
            const double x = fr.x0 + (fr.x1 - fr.x0) * k / 3, y = fr.y0 + (fr.y1 - fr.y0) * k / 3;
            ob.line({x, fr.y0, 0}, {x, fr.y1, 0}, 0.6, kGuideLine);
            ob.line({fr.x0, y, 0}, {fr.x1, y, 0}, 0.6, kGuideLine);
        }
    auto inset = [&](double k) { return Rect{fr.x0 * k, fr.y0 * k, fr.x1 * k, fr.y1 * k}; };
    if (m_overlays.action_safe) ob.rect_outline(inset(kActionSafe), 0.6, kGuideLine);
    if (m_overlays.title_safe) ob.rect_outline(inset(kTitleSafe), 0.6, kGuideLine);
    if (m_overlays.transfer > 0) add_transfer_grid(ob, fr, m_overlays.transfer, m_overlays.transfer_diagonals, 0.6, kTransferLine);

    // Light handles (on the Light page): a square in the light's colour, a
    // line to where it aims; the shadow-casting key is larger.
    if (m_show_lights) {
        Vec3 aim;
        const bool aim_ok = visible(m_camera, a, light_target(), aim);
        for (int i = 0; i < int(m_lights.size()); ++i) {
            const Light& l = m_lights[i];
            Vec3 p;
            if (!light_handle(i, p)) continue;
            const Vec3 c = l.color;
            const float alpha = l.on ? 1.0f : 0.35f;
            if (aim_ok) ob.line(p, aim, 0.6, Rgba{float(c.x), float(c.y), float(c.z), 0.35f * alpha});
            const double size = l.casts_shadow ? 8 : 6;
            ob.marker(p, size + 1.5, Rgba{0, 0, 0, 0.8f * alpha});
            ob.marker(p, size, Rgba{float(c.x), float(c.y), float(c.z), alpha});
        }
    }
}

// ── Frames: shadow map, scene, ink ──────────────────────────────────────────

void Viewport::draw_shadow_map() {
    m_shadow_light = -1;
    if (!m_shadow_fbo || !m_shadow_program) return;
    for (int i = 0; i < int(m_lights.size()); ++i)
        if (m_lights[i].on && m_lights[i].casts_shadow && m_lights[i].intensity > 0) {
            m_shadow_light = i;
            break;
        }
    if (m_shadow_light < 0) return;
    const double S = stature();
    m_shadow_mat = shadow_matrix(m_lights[m_shadow_light].position, light_target(), 0.75 * S);

    glBindFramebuffer(GL_FRAMEBUFFER, m_shadow_fbo);
    glViewport(0, 0, kShadowSize, kShadowSize);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_FRONT);               // back faces only: no acne on lit surfaces
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.5f, 2.0f);
    const WorldPose wp = forward_kinematics(m_skeleton, m_figure.pose);
    const auto bones = skinning_matrices(m_skeleton, wp);
    const Mat4 model = m_figure.placement.matrix();
    glUseProgram(m_shadow_program);
    glUniformMatrix4fv(glGetUniformLocation(m_shadow_program, "u_view_proj"), 1, GL_FALSE, m_shadow_mat.m);
    glUniformMatrix4fv(glGetUniformLocation(m_shadow_program, "u_model"), 1, GL_FALSE, model.m);
    glUniformMatrix4fv(glGetUniformLocation(m_shadow_program, "u_bones[0]"), kJointCount, GL_FALSE, bones[0].m);
    if (m_overlays.boxes) {
        glBindVertexArray(m_box_vao);
        glDrawElements(GL_TRIANGLES, m_box_index_count, GL_UNSIGNED_INT, nullptr);
    } else {
        glBindVertexArray(m_body_vao);
        glDrawElements(GL_TRIANGLES, m_index_count, GL_UNSIGNED_INT, nullptr);
    }
    glBindVertexArray(0);
    glDisable(GL_POLYGON_OFFSET_FILL);
    glCullFace(GL_BACK);
}

bool Viewport::ensure_ink_targets(int w, int h) {
    if (m_ink_fbo && m_ink_w == w && m_ink_h == h) return true;
    if (!m_ink_fbo) {
        glGenFramebuffers(1, &m_ink_fbo);
        glGenTextures(1, &m_ink_color);
        glGenTextures(1, &m_ink_normal);
        glGenTextures(1, &m_ink_depth);
    }
    auto setup = [](unsigned tex, GLenum internal, GLenum format, GLenum type, int w, int h) {
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexImage2D(GL_TEXTURE_2D, 0, internal, w, h, 0, format, type, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    };
    setup(m_ink_color, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, w, h);
    setup(m_ink_normal, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, w, h);
    setup(m_ink_depth, GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, w, h);
    glBindFramebuffer(GL_FRAMEBUFFER, m_ink_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_ink_color, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, m_ink_normal, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, m_ink_depth, 0);
    m_ink_w = w;
    m_ink_h = h;
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        m_ink_w = m_ink_h = 0;
        return false;
    }
    return true;
}

void Viewport::render_image(unsigned target, int w, int h, const Mat4& view_proj, const Vec3& eye, double near_m,
                            double far_m, bool ortho) {
    draw_shadow_map();

    const Vec3 back = m_look.style == Style::Ink ? kPaper : m_look.style == Style::Blue ? kBluePaper : kBackground;
    const bool ink = m_look.style != Style::Shaded && m_ink_program && ensure_ink_targets(w, h);
    if (ink) {
        glBindFramebuffer(GL_FRAMEBUFFER, m_ink_fbo);
        const GLenum bufs[] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
        glDrawBuffers(2, bufs);
        glViewport(0, 0, w, h);
        const float c0[] = {float(back.x), float(back.y), float(back.z), m_transparent ? 0.0f : 1.0f},
                    c1[] = {0.5f, 1.0f, 0.5f, 0.0f};
        glClearBufferfv(GL_COLOR, 0, c0);
        glClearBufferfv(GL_COLOR, 1, c1);
        glClear(GL_DEPTH_BUFFER_BIT);
        draw_scene(view_proj, eye);

        glBindFramebuffer(GL_FRAMEBUFFER, target);
        glViewport(0, 0, w, h);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);
        glUseProgram(m_ink_program);
        const unsigned tex[] = {m_ink_color, m_ink_normal, m_ink_depth};
        const char* names[] = {"u_color", "u_normal", "u_depth"};
        for (int i = 0; i < 3; ++i) {
            glActiveTexture(GL_TEXTURE0 + i);
            glBindTexture(GL_TEXTURE_2D, tex[i]);
            glUniform1i(glGetUniformLocation(m_ink_program, names[i]), i);
        }
        glActiveTexture(GL_TEXTURE0);
        const double scale = m_line_scale > 0 ? m_line_scale : double(get_scale_factor());   // HiDPI, exports
        glUniform2f(glGetUniformLocation(m_ink_program, "u_texel"), 1.0f / w, 1.0f / h);
        glUniform1f(glGetUniformLocation(m_ink_program, "u_weight"), float(m_look.line_weight * std::max(scale, 0.5)));
        const Vec3& lc = m_look.style == Style::Blue ? kNonPhotoBlue : m_look.line_color;
        glUniform3f(glGetUniformLocation(m_ink_program, "u_line"), float(lc.x), float(lc.y), float(lc.z));
        glUniform1f(glGetUniformLocation(m_ink_program, "u_near"), float(near_m));
        glUniform1f(glGetUniformLocation(m_ink_program, "u_far"), float(far_m));
        glUniform1i(glGetUniformLocation(m_ink_program, "u_ortho"), ortho ? 1 : 0);
        glUniform1i(glGetUniformLocation(m_ink_program, "u_on"), 1);
        glBindVertexArray(m_ink_vao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);
        glUseProgram(0);
    } else {
        glBindFramebuffer(GL_FRAMEBUFFER, target);
        glViewport(0, 0, w, h);
        glClearColor(float(back.x), float(back.y), float(back.z), m_transparent ? 0.0f : 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        draw_scene(view_proj, eye);
    }
}

bool Viewport::on_render(const Glib::RefPtr<Gdk::GLContext>&) {
    GLint target = 0;
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &target);
    glClearColor(float(kBackground.x), float(kBackground.y), float(kBackground.z), 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (!m_body_program || !m_floor_program || !m_overlay_program) return true;
    if (m_mesh_dirty) upload_mesh();
    static bool first = true;
    if (first) startup_mark("viewport: first frame start");
    const int w = std::max(1, get_width()) * get_scale_factor(), h = std::max(1, get_height()) * get_scale_factor();
    render_image(unsigned(target), w, h, m_camera.projection(aspect()) * m_camera.view(), m_camera.eye(), 0.05, 200.0,
                 m_camera.ortho());
    glBindFramebuffer(GL_FRAMEBUFFER, unsigned(target));
    glViewport(0, 0, w, h);
    if (first) {
        glFinish();
        startup_mark("viewport: first frame drawn");
        first = false;
    }

    std::vector<float> v;
    build_overlays(v, forward_kinematics(m_skeleton, m_figure.pose));
    if (!v.empty()) {
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glUseProgram(m_overlay_program);
        glBindVertexArray(m_overlay_vao);
        glBindBuffer(GL_ARRAY_BUFFER, m_overlay_vbo);
        glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(v.size() * sizeof(float)), v.data(), GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, GLsizei(v.size() / 6));
        glDisable(GL_BLEND);
        glBindVertexArray(0);
        glUseProgram(0);
    }

    // Camera readout, when it changes.
    std::string info;
    if (m_camera.ortho()) {
        info = std::format("Orthographic, {:.2f} m tall", m_camera.ortho_height);
    } else {
        double tilt = std::round(-m_camera.pitch_deg);
        if (tilt == 0) tilt = 0;  // no "-0"
        info = std::format("{:.0f} mm, camera {:.2f} m high, tilt {:+.0f}°{}", m_camera.focal_mm, m_camera.eye().y, tilt, m_camera.roll_deg != 0 ? std::format(", Dutch {:.0f}°", m_camera.roll_deg) : "");
    }
    if (info != m_last_info) {
        m_last_info = info;
        Glib::signal_idle().connect_once([this, info] { m_camera_info.emit(info); });
    }
    return true;
}

Glib::RefPtr<Gdk::Texture> Viewport::render_thumbnail(int width) {
    const Rect fr = guide_rect();
    const double frame_aspect = aspect() * (fr.x1 - fr.x0) / (fr.y1 - fr.y0);
    const int w = std::max(16, width), h = std::max(16, int(std::lround(width / frame_aspect)));
    return render_offscreen(m_camera, aspect(), fr, w, h, false);
}

int Viewport::max_render_size() {
    if (!get_realized()) return 4096;
    make_current();
    if (has_error()) return 4096;
    GLint tex = 0, rb = 0, vp[2] = {0, 0};
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &tex);
    glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &rb);
    glGetIntegerv(GL_MAX_VIEWPORT_DIMS, vp);
    return std::max(256, std::min({tex, rb, vp[0], vp[1], 16384}));
}

Glib::RefPtr<Gdk::Texture> Viewport::render_offscreen(const Camera& cam, double view_aspect, const Rect& guide, int w,
                                                      int h, bool transparent, bool transfer_grid) {
    if (!get_realized() || !m_body_program) return {};
    make_current();
    if (has_error()) return {};
    if (m_mesh_dirty) upload_mesh();
    const int limit = max_render_size();
    make_current();
    w = std::clamp(w, 1, limit);
    h = std::clamp(h, 1, limit);

    unsigned fbo = 0, rbs[2] = {0, 0};
    glGenFramebuffers(1, &fbo);
    glGenRenderbuffers(2, rbs);
    glBindRenderbuffer(GL_RENDERBUFFER, rbs[0]);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, w, h);
    glBindRenderbuffer(GL_RENDERBUFFER, rbs[1]);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rbs[0]);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rbs[1]);

    Glib::RefPtr<Gdk::Texture> tex;
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE) {
        m_transparent = transparent;
        m_offscreen = true;
        // Lines keep the weight they have in the view, relative to the frame.
        m_line_scale = double(h) / std::max(1.0, (guide.y1 - guide.y0) / 2 * std::max(1, get_height()));
        render_image(fbo, w, h, crop_matrix(guide) * cam.projection(view_aspect) * cam.view(), cam.eye(), 0.05, 200.0,
                     cam.ortho());
        m_transparent = false;
        m_offscreen = false;
        m_line_scale = 0;
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        if (transfer_grid && m_overlays.transfer > 0 && m_overlay_program) {
            // The grid over the whole image (the image is the frame), lines ~1 px per 800.
            std::vector<float> v;
            OverlayBuilder ob{v, double(w), double(h)};
            add_transfer_grid(ob, Rect{}, m_overlays.transfer, m_overlays.transfer_diagonals,
                              std::max(0.6, std::max(w, h) / 1600.0), kTransferLine);
            glViewport(0, 0, w, h);
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_CULL_FACE);
            glEnable(GL_BLEND);
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            glUseProgram(m_overlay_program);
            glBindVertexArray(m_overlay_vao);
            glBindBuffer(GL_ARRAY_BUFFER, m_overlay_vbo);
            glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(v.size() * sizeof(float)), v.data(), GL_STREAM_DRAW);
            glDrawArrays(GL_TRIANGLES, 0, GLsizei(v.size() / 6));
            glDisable(GL_BLEND);
            glBindVertexArray(0);
            glUseProgram(0);
        }
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        std::vector<unsigned char> px(std::size_t(w) * h * 4), flipped(px.size());
        glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        for (int row = 0; row < h; ++row)   // GL rows run bottom-up
            std::memcpy(&flipped[std::size_t(row) * w * 4], &px[std::size_t(h - 1 - row) * w * 4], std::size_t(w) * 4);
        GBytes* bytes = g_bytes_new(flipped.data(), flipped.size());
        GdkTexture* t = gdk_memory_texture_new(w, h, GDK_MEMORY_R8G8B8A8, bytes, std::size_t(w) * 4);
        g_bytes_unref(bytes);
        tex = Glib::wrap(t);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fbo);
    glDeleteRenderbuffers(2, rbs);
    attach_buffers();   // back to the GLArea's own framebuffer
    queue_render();
    return tex;
}

}  // namespace mannequin

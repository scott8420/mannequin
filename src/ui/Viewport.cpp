#include "ui/Viewport.hpp"

#include <epoxy/gl.h>
#include <gtk/gtk.h>
#include <giomm/resource.h>
#include <gtkmm/eventcontrollerkey.h>
#include <gtkmm/eventcontrollermotion.h>
#include <gtkmm/eventcontrollerscroll.h>
#include <gtkmm/gestureclick.h>
#include <gtkmm/gesturedrag.h>
#include <gtkmm/gesturezoom.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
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
const Vec3 kGround{lin(0.24), lin(0.24), lin(0.26)};
const Vec3 kGridLine{lin(0.34), lin(0.34), lin(0.37)};
const Vec3 kWood{lin(0.80), lin(0.64), lin(0.47)};
const Vec3 kAccent{lin(0.98), lin(0.62), lin(0.30)};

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

    const Scene defaults = default_scene();
    m_light = defaults.lights.front();
    m_ambient = defaults.ambient;
    m_camera.pitch_deg = 4;
    m_figure = defaults.figures.front();
    rebuild_mesh();
    frame_figure();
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
    // Bounds of the posed, placed mesh.
    const auto skin = skinning_matrices(m_skeleton, forward_kinematics(m_skeleton, m_figure.pose));
    const Mat4 model = m_figure.placement.matrix();
    Vec3 lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
    for (const MeshVertex& v : m_mesh.vertices) {
        const Vec3 p = model.transform_point(skin[v.joint[0]].transform_point(v.position));
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    const int width = get_width() > 1 ? get_width() : 900, height = get_height() > 1 ? get_height() : 700;
    m_camera.frame(lo, hi, double(width) / height);
    m_framed = true;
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

double Viewport::metres_per_pixel() const {
    return m_camera.distance * kSensorHeightMm / m_camera.focal_mm / std::max(1, get_height());
}

double Viewport::metres_per_pixel_at(const Vec3& world) const {
    const double depth = std::max(0.05, dot(world - m_camera.eye(), m_camera.forward()));
    return depth * kSensorHeightMm / m_camera.focal_mm / std::max(1, get_height());
}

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

// ── Pose drags ──────────────────────────────────────────────────────────────

void Viewport::setup_pose_drag(Gtk::GestureDrag& drag, double x, double y) {
    const bool shift = has(drag.get_current_event_state(), Gdk::ModifierType::SHIFT_MASK);
    m_drag_figure = m_figure;
    m_drag_x = x;
    m_drag_y = y;
    m_moved = false;
    m_drag_total = 0;

    // A ring of the selected joint wins over the body under it.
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
    case PoseDrag::Click:
    case PoseDrag::None: return;
    }
    m_edited.emit(false);
    queue_render();
}

void Viewport::pose_drag_end(double, double) {
    if (!m_moved) {
        if (m_pose_drag == PoseDrag::Click) select(-1);
    } else if (m_pose_drag != PoseDrag::Click && m_pose_drag != PoseDrag::None) {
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
            const double k = m_drag_camera.distance * kSensorHeightMm / m_drag_camera.focal_mm / std::max(1, get_height());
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
            if (ctrl || alt) return false;   // leave shortcuts to the window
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
    Gtk::GLArea::on_realize();
    make_current();
    if (has_error()) return;

    m_body_program = link("body.vert", "body.frag", {"a_pos", "a_normal", "a_joints", "a_weights", "a_pick"});
    m_floor_program = link("floor.vert", "floor.frag", {"a_xz"});
    m_overlay_program = link("overlay.vert", "overlay.frag", {"a_ndc", "a_color"});

    glGenVertexArrays(1, &m_body_vao);
    glGenBuffers(1, &m_body_vbo);
    glGenBuffers(1, &m_body_ibo);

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
        const unsigned buffers[] = {m_body_vbo, m_body_ibo, m_floor_vbo, m_overlay_vbo};
        glDeleteBuffers(4, buffers);
        const unsigned arrays[] = {m_body_vao, m_floor_vao, m_overlay_vao};
        glDeleteVertexArrays(3, arrays);
        glDeleteProgram(m_body_program);
        glDeleteProgram(m_floor_program);
        glDeleteProgram(m_overlay_program);
    }
    m_body_vbo = m_body_ibo = m_floor_vbo = m_overlay_vbo = 0;
    m_body_vao = m_floor_vao = m_overlay_vao = 0;
    m_body_program = m_floor_program = m_overlay_program = 0;
    Gtk::GLArea::on_unrealize();
}

void Viewport::upload_mesh() {
    // Interleaved: position 3, normal 3, joints 2, weights 2, pick 1.
    constexpr int kFloats = 11;
    std::vector<float> v;
    v.reserve(m_mesh.vertices.size() * kFloats);
    for (const MeshVertex& mv : m_mesh.vertices) {
        v.insert(v.end(), {float(mv.position.x), float(mv.position.y), float(mv.position.z),
                           float(mv.normal.x), float(mv.normal.y), float(mv.normal.z),
                           float(mv.joint[0]), float(mv.joint[1]), float(mv.weight[0]), float(mv.weight[1]),
                           float(mv.pick)});
    }
    glBindVertexArray(m_body_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_body_vbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(v.size() * sizeof(float)), v.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_body_ibo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(m_mesh.indices.size() * sizeof(std::uint32_t)), m_mesh.indices.data(),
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
    m_index_count = int(m_mesh.indices.size());
    m_mesh_dirty = false;
}

bool Viewport::on_render(const Glib::RefPtr<Gdk::GLContext>&) {
    glClearColor(float(kBackground.x), float(kBackground.y), float(kBackground.z), 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (!m_body_program || !m_floor_program || !m_overlay_program) return true;
    if (m_mesh_dirty) upload_mesh();

    const Mat4 view_proj = m_camera.projection(aspect()) * m_camera.view();
    const Vec3 eye = m_camera.eye();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    // Body.
    const WorldPose wp = forward_kinematics(m_skeleton, m_figure.pose);
    const auto bones = skinning_matrices(m_skeleton, wp);
    const Mat4 model = m_figure.placement.matrix();
    glUseProgram(m_body_program);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_view_proj"), 1, GL_FALSE, view_proj.m);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_model"), 1, GL_FALSE, model.m);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_bones[0]"), kJointCount, GL_FALSE, bones[0].m);
    uniform3(m_body_program, "u_eye", eye);
    uniform3(m_body_program, "u_light_pos", m_light.position);
    uniform3(m_body_program, "u_light_color", m_light.on ? m_light.color * m_light.intensity : Vec3{});
    glUniform1f(glGetUniformLocation(m_body_program, "u_ambient"), float(m_ambient));
    uniform3(m_body_program, "u_base", kWood);
    uniform3(m_body_program, "u_accent", kAccent);
    glUniform1f(glGetUniformLocation(m_body_program, "u_selected"), float(m_selected));
    glBindVertexArray(m_body_vao);
    glDrawElements(GL_TRIANGLES, m_index_count, GL_UNSIGNED_INT, nullptr);

    // Floor (both sides visible: the camera may dip below it).
    glDisable(GL_CULL_FACE);
    glEnable(GL_POLYGON_OFFSET_FILL);   // the soles sit exactly on y = 0: keep them in front
    glPolygonOffset(1.0f, 1.0f);
    glUseProgram(m_floor_program);
    glUniformMatrix4fv(glGetUniformLocation(m_floor_program, "u_view_proj"), 1, GL_FALSE, view_proj.m);
    glUniform1f(glGetUniformLocation(m_floor_program, "u_size"), 40.0f);
    uniform3(m_floor_program, "u_eye", eye);
    uniform3(m_floor_program, "u_ground", kGround);
    uniform3(m_floor_program, "u_line", kGridLine);
    uniform3(m_floor_program, "u_background", {lin(kBackground.x), lin(kBackground.y), lin(kBackground.z)});
    glBindVertexArray(m_floor_vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glDisable(GL_POLYGON_OFFSET_FILL);

    // Rotation rings of the selected joint, on top of everything, as
    // screen-space ribbons a few pixels wide.
    if (m_selected >= 0) {
        const Vec3 centre = m_figure.placement.to_world(wp.pos(static_cast<J>(m_selected)));
        const double w = std::max(1, get_width()), h = std::max(1, get_height());
        std::vector<float> v;
        const auto rs = rings();
        for (int i = 0; i < int(rs.size()); ++i) {
            const Ring& r = rs[i];
            const auto [u, b] = plane_basis(r.axis_world);
            const bool hot = i == m_hover_ring && m_pose_drag == PoseDrag::None;
            const double half_px = hot ? 2.5 : 1.4;
            const float alpha = hot ? 1.0f : 0.85f;
            constexpr int kSeg = 96;
            std::vector<Vec3> pts;
            for (int k = 0; k <= kSeg; ++k) {
                const double th = 2 * kPi * k / kSeg;
                pts.push_back(m_camera.project(aspect(), centre + (u * std::cos(th) + b * std::sin(th)) * r.radius));
            }
            for (int k = 0; k < kSeg; ++k) {
                const Vec3 p0 = pts[k], p1 = pts[k + 1];
                // Perpendicular in pixels, back to NDC.
                const double sx = (p1.x - p0.x) * w, sy = (p1.y - p0.y) * h;
                const double len = std::hypot(sx, sy);
                if (len < 1e-9) continue;
                const double nx = -sy / len * half_px * 2 / w, ny = sx / len * half_px * 2 / h;
                const float c[4] = {r.color[0], r.color[1], r.color[2], alpha};
                auto put = [&](double x, double y) { v.insert(v.end(), {float(x), float(y), c[0], c[1], c[2], c[3]}); };
                put(p0.x - nx, p0.y - ny); put(p0.x + nx, p0.y + ny); put(p1.x + nx, p1.y + ny);
                put(p0.x - nx, p0.y - ny); put(p1.x + nx, p1.y + ny); put(p1.x - nx, p1.y - ny);
            }
        }
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glUseProgram(m_overlay_program);
        glBindVertexArray(m_overlay_vao);
        glBindBuffer(GL_ARRAY_BUFFER, m_overlay_vbo);
        glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(v.size() * sizeof(float)), v.data(), GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, GLsizei(v.size() / 6));
        glDisable(GL_BLEND);
    }

    glBindVertexArray(0);
    glUseProgram(0);
    return true;
}

}  // namespace mannequin

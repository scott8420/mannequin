#include "ui/Viewport.hpp"

#include <epoxy/gl.h>
#include <gtk/gtk.h>
#include <giomm/resource.h>
#include <gtkmm/eventcontrollerkey.h>
#include <gtkmm/eventcontrollerscroll.h>
#include <gtkmm/gestureclick.h>
#include <gtkmm/gesturedrag.h>
#include <gtkmm/gesturezoom.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace mannequin {
namespace {

constexpr const char* kShaderPath = "/io/github/scott8420/Mannequin/shaders/";
constexpr double kLenses[] = {18, 24, 28, 35, 50, 85, 135, 200};

// Colours in linear light (the shaders convert to sRGB at the end).
double lin(double srgb) { return std::pow(srgb, 2.2); }
const Vec3 kBackground{0.16, 0.16, 0.18};  // sRGB, the clear colour
const Vec3 kGround{lin(0.24), lin(0.24), lin(0.26)};
const Vec3 kGridLine{lin(0.34), lin(0.34), lin(0.37)};
const Vec3 kWood{lin(0.80), lin(0.64), lin(0.47)};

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

Mat4 placement_matrix(const Placement& p) {
    return Mat4::rigid(Quat::axis_angle({0, 1, 0}, deg2rad(p.heading_deg)), p.position);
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
    set_body(preset(Preset::AdultMale));
    setup_controllers();
}

void Viewport::set_body(const BodyParams& body) {
    m_body = body;
    m_skeleton = build_rest_skeleton(body);
    m_mesh = build_mannequin_mesh(m_skeleton, body);
    m_mesh_dirty = true;
    if (!m_framed) frame_figure();
    queue_render();
}

void Viewport::set_pose(const Pose& pose) {
    m_pose = pose;
    queue_render();
}

void Viewport::frame_figure() {
    // Bounds of the posed, placed mesh.
    const WorldPose w = forward_kinematics(m_skeleton, m_pose);
    const auto skin = skinning_matrices(m_skeleton, w);
    const Mat4 model = placement_matrix(m_placement);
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

void Viewport::camera_changed() { queue_render(); }

double Viewport::metres_per_pixel() const {
    // Visible height at the target plane, over the widget's height.
    return m_camera.distance * kSensorHeightMm / m_camera.focal_mm / std::max(1, get_height());
}

void Viewport::setup_controllers() {
    // Focus on any click, so the keys work.
    auto click = Gtk::GestureClick::create();
    click->set_button(0);
    click->signal_pressed().connect([this](int, double, double) { grab_focus(); });
    add_controller(click);

    auto drag = Gtk::GestureDrag::create();
    drag->set_button(0);
    drag->signal_drag_begin().connect([this, d = drag.get()](double, double) {
        const unsigned button = d->get_current_button();
        const auto mods = d->get_current_event_state();
        const bool alt = (mods & Gdk::ModifierType::ALT_MASK) == Gdk::ModifierType::ALT_MASK;
        const bool shift = (mods & Gdk::ModifierType::SHIFT_MASK) == Gdk::ModifierType::SHIFT_MASK;
        const bool ctrl = (mods & Gdk::ModifierType::CONTROL_MASK) == Gdk::ModifierType::CONTROL_MASK;
        m_drag = DragMode::None;
        if (button == GDK_BUTTON_MIDDLE || (button == GDK_BUTTON_PRIMARY && alt))
            m_drag = shift ? DragMode::Pan : ctrl ? DragMode::Dolly : DragMode::Orbit;
        if (m_drag == DragMode::None) {
            d->set_state(Gtk::EventSequenceState::DENIED);  // leave it for picking (M3)
            return;
        }
        d->set_state(Gtk::EventSequenceState::CLAIMED);
        m_drag_start = m_camera;
    });
    drag->signal_drag_update().connect([this](double dx, double dy) {
        if (m_drag == DragMode::None) return;
        m_camera = m_drag_start;
        switch (m_drag) {
        case DragMode::Orbit: m_camera.orbit(-dx * 0.4, dy * 0.4); break;
        case DragMode::Pan: {
            const double k = m_drag_start.distance * kSensorHeightMm / m_drag_start.focal_mm / std::max(1, get_height());
            m_camera.pan(-dx * k, dy * k);
            break;
        }
        case DragMode::Dolly: m_camera.dolly(std::exp(dy * 0.006)); break;
        case DragMode::None: break;
        }
        camera_changed();
    });
    drag->signal_drag_end().connect([this](double, double) { m_drag = DragMode::None; });
    add_controller(drag);

    auto scroll = Gtk::EventControllerScroll::create();
    scroll->set_flags(Gtk::EventControllerScroll::Flags::BOTH_AXES);
    scroll->signal_scroll().connect(
        [this, s = scroll.get()](double dx, double dy) {
            const auto mods = s->get_current_event_state();
            const bool shift = (mods & Gdk::ModifierType::SHIFT_MASK) == Gdk::ModifierType::SHIFT_MASK;
            const bool ctrl = (mods & Gdk::ModifierType::CONTROL_MASK) == Gdk::ModifierType::CONTROL_MASK;
            const bool wheel = gtk_event_controller_scroll_get_unit(s->gobj()) == GDK_SCROLL_UNIT_WHEEL;
            if (wheel) {
                if (ctrl) {
                    // Ctrl + wheel steps through the standard lenses.
                    const double f = m_camera.focal_mm;
                    double next = f;
                    if (dy < 0) { for (double l : kLenses) if (l > f + 0.5) { next = l; break; } }
                    else        { for (double l : kLenses) if (l < f - 0.5) next = l; }
                    set_focal(next);
                } else {
                    m_camera.dolly(std::pow(1.12, dy));
                }
            } else if (ctrl) {
                m_camera.dolly(std::exp(dy * 0.01));
            } else if (shift) {
                const double k = metres_per_pixel();
                m_camera.pan(dx * k, -dy * k);
            } else {
                m_camera.orbit(-dx * 0.3, -dy * 0.3);
            }
            camera_changed();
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
        camera_changed();
    });
    add_controller(zoom);

    auto keys = Gtk::EventControllerKey::create();
    keys->signal_key_pressed().connect(
        [this](guint key, guint, Gdk::ModifierType mods) {
            const bool shift = (mods & Gdk::ModifierType::SHIFT_MASK) == Gdk::ModifierType::SHIFT_MASK;
            const double step = 5, k = metres_per_pixel() * 20;
            switch (key) {
            case GDK_KEY_Left:  shift ? m_camera.pan(-k, 0) : m_camera.orbit(step, 0); break;
            case GDK_KEY_Right: shift ? m_camera.pan(k, 0) : m_camera.orbit(-step, 0); break;
            case GDK_KEY_Up:    shift ? m_camera.pan(0, k) : m_camera.orbit(0, step); break;
            case GDK_KEY_Down:  shift ? m_camera.pan(0, -k) : m_camera.orbit(0, -step); break;
            case GDK_KEY_plus: case GDK_KEY_equal: case GDK_KEY_KP_Add: case GDK_KEY_Page_Up:
                m_camera.dolly(1 / 1.12); break;
            case GDK_KEY_minus: case GDK_KEY_KP_Subtract: case GDK_KEY_Page_Down:
                m_camera.dolly(1.12); break;
            case GDK_KEY_bracketleft: case GDK_KEY_braceleft:
            case GDK_KEY_bracketright: case GDK_KEY_braceright: {
                const bool up = key == GDK_KEY_bracketright || key == GDK_KEY_braceright;
                const double f = m_camera.focal_mm;
                double next = f;
                if (up) { for (double l : kLenses) if (l > f + 0.5) { next = l; break; } }
                else    { for (double l : kLenses) if (l < f - 0.5) next = l; }
                set_focal(next, shift);   // Shift: dolly zoom
                break;
            }
            case GDK_KEY_Home: case GDK_KEY_f: case GDK_KEY_F: frame_figure(); break;
            default: return false;
            }
            camera_changed();
            return true;
        },
        false);
    add_controller(keys);
}

void Viewport::on_realize() {
    Gtk::GLArea::on_realize();
    make_current();
    if (has_error()) return;

    m_body_program = link("body.vert", "body.frag", {"a_pos", "a_normal", "a_joints", "a_weights"});
    m_floor_program = link("floor.vert", "floor.frag", {"a_xz"});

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
    glBindVertexArray(0);
    m_mesh_dirty = true;
}

void Viewport::on_unrealize() {
    make_current();
    if (!has_error()) {
        const unsigned buffers[] = {m_body_vbo, m_body_ibo, m_floor_vbo};
        glDeleteBuffers(3, buffers);
        const unsigned arrays[] = {m_body_vao, m_floor_vao};
        glDeleteVertexArrays(2, arrays);
        glDeleteProgram(m_body_program);
        glDeleteProgram(m_floor_program);
    }
    m_body_vbo = m_body_ibo = m_floor_vbo = m_body_vao = m_floor_vao = 0;
    m_body_program = m_floor_program = 0;
    Gtk::GLArea::on_unrealize();
}

void Viewport::upload_mesh() {
    // Interleaved: position 3, normal 3, joints 2, weights 2.
    std::vector<float> v;
    v.reserve(m_mesh.vertices.size() * 10);
    for (const MeshVertex& mv : m_mesh.vertices) {
        v.insert(v.end(), {float(mv.position.x), float(mv.position.y), float(mv.position.z),
                           float(mv.normal.x), float(mv.normal.y), float(mv.normal.z),
                           float(mv.joint[0]), float(mv.joint[1]), float(mv.weight[0]), float(mv.weight[1])});
    }
    glBindVertexArray(m_body_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_body_vbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(v.size() * sizeof(float)), v.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_body_ibo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(m_mesh.indices.size() * sizeof(std::uint32_t)), m_mesh.indices.data(),
                 GL_STATIC_DRAW);
    const GLsizei stride = 10 * sizeof(float);
    const int sizes[] = {3, 3, 2, 2};
    std::size_t offset = 0;
    for (int a = 0; a < 4; ++a) {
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
    if (!m_body_program || !m_floor_program) return true;
    if (m_mesh_dirty) upload_mesh();

    const int w = std::max(1, get_width()), h = std::max(1, get_height());
    const Mat4 view_proj = m_camera.projection(double(w) / h) * m_camera.view();
    const Vec3 eye = m_camera.eye();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    // Body.
    const WorldPose wp = forward_kinematics(m_skeleton, m_pose);
    const auto bones = skinning_matrices(m_skeleton, wp);
    const Mat4 model = placement_matrix(m_placement);
    glUseProgram(m_body_program);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_view_proj"), 1, GL_FALSE, view_proj.m);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_model"), 1, GL_FALSE, model.m);
    glUniformMatrix4fv(glGetUniformLocation(m_body_program, "u_bones[0]"), kJointCount, GL_FALSE, bones[0].m);
    uniform3(m_body_program, "u_eye", eye);
    uniform3(m_body_program, "u_light_pos", m_light.position);
    uniform3(m_body_program, "u_light_color", m_light.on ? m_light.color * m_light.intensity : Vec3{});
    glUniform1f(glGetUniformLocation(m_body_program, "u_ambient"), float(m_ambient));
    uniform3(m_body_program, "u_base", kWood);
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

    glBindVertexArray(0);
    glUseProgram(0);
    return true;
}

}  // namespace mannequin

#include "ui/Viewport.hpp"

#include <epoxy/gl.h>
#include <gtk/gtk.h>
#include <giomm/resource.h>

#include <cmath>
#include <vector>

namespace mannequin {
namespace {

std::string resource_text(const char* path) {
    auto bytes = Gio::Resource::lookup_data_global(path);
    gsize size = 0;
    auto* data = static_cast<const char*>(bytes->get_data(size));
    return {data, size};
}

unsigned compile(GLenum type, const std::string& src) {
    const unsigned s = glCreateShader(type);
    const char* p = src.c_str();
    glShaderSource(s, 1, &p, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        g_warning("Mannequin: shader compile failed: %s", log);
    }
    return s;
}

// Perspective * view, column-major. Camera on +z looking at the figure's middle.
Mat4 camera(float aspect, float stature) {
    const float focal_mm = 50.0f;
    const float fovy = 2.0f * std::atan(12.0f / focal_mm);   // 24 mm sensor height (35 mm film)
    const float f = 1.0f / std::tan(fovy / 2), n = 0.1f, far = 100.0f;
    const float dist = stature * 1.15f / (2.0f * std::tan(fovy / 2)) + 0.3f;
    const float cy = stature * 0.5f;
    Mat4 m;
    float* a = m.m;
    for (int i = 0; i < 16; ++i) a[i] = 0;
    a[0] = f / aspect;
    a[5] = f;
    a[10] = (far + n) / (n - far);
    a[11] = -1;
    a[14] = 2 * far * n / (n - far);
    // view = translate(0, -cy, -dist): fold into column 3.
    a[12] = 0;
    a[13] = a[5] * -cy;
    a[14] += a[10] * -dist;
    a[15] = a[11] * -dist;
    return m;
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
    m_skeleton = build_rest_skeleton(preset(Preset::AdultMale));
}

void Viewport::set_body(const BodyParams& body) {
    m_skeleton = build_rest_skeleton(body);
    m_dirty = true;
    queue_render();
}

void Viewport::on_realize() {
    Gtk::GLArea::on_realize();
    make_current();
    if (has_error()) return;

    const unsigned vs = compile(GL_VERTEX_SHADER, resource_text("/io/github/scott8420/Mannequin/shaders/lines.vert"));
    const unsigned fs = compile(GL_FRAGMENT_SHADER, resource_text("/io/github/scott8420/Mannequin/shaders/lines.frag"));
    m_program = glCreateProgram();
    glAttachShader(m_program, vs);
    glAttachShader(m_program, fs);
    glBindAttribLocation(m_program, 0, "a_pos");
    glBindAttribLocation(m_program, 1, "a_color");
    glLinkProgram(m_program);
    glDeleteShader(vs);
    glDeleteShader(fs);

    glGenVertexArrays(1, &m_vao);
    glGenBuffers(1, &m_vbo);
    m_dirty = true;
}

void Viewport::on_unrealize() {
    make_current();
    if (!has_error()) {
        glDeleteBuffers(1, &m_vbo);
        glDeleteVertexArrays(1, &m_vao);
        glDeleteProgram(m_program);
    }
    m_vbo = m_vao = m_program = 0;
    Gtk::GLArea::on_unrealize();
}

void Viewport::upload() {
    struct V { float x, y, z, r, g, b; };
    std::vector<V> v;
    auto push = [&](Vec3 p, float r, float g, float b) {
        v.push_back({float(p.x), float(p.y), float(p.z), r, g, b});
    };

    // Floor grid, 4 m square, 0.5 m spacing.
    for (int i = -4; i <= 4; ++i) {
        const double t = i * 0.5;
        push({t, 0, -2}, 0.35f, 0.35f, 0.38f); push({t, 0, 2}, 0.35f, 0.35f, 0.38f);
        push({-2, 0, t}, 0.35f, 0.35f, 0.38f); push({2, 0, t}, 0.35f, 0.35f, 0.38f);
    }
    m_grid_vertices = int(v.size());

    // Bones: one line from each joint to its parent, plus the head to the crown.
    for (int i = 1; i < kJointCount; ++i) {
        const J j = static_cast<J>(i), p = static_cast<J>(m_skeleton.joints[i].parent);
        push(m_skeleton.rest_world(p), 0.85f, 0.70f, 0.50f);
        push(m_skeleton.rest_world(j), 0.85f, 0.70f, 0.50f);
    }
    push(m_skeleton.rest_world(J::Head), 0.85f, 0.70f, 0.50f);
    push({0, m_skeleton.landmarks.crown, 0}, 0.85f, 0.70f, 0.50f);
    m_line_vertices = int(v.size()) - m_grid_vertices;

    // Joints as points.
    for (int i = 0; i < kJointCount; ++i) push(m_skeleton.rest_world(static_cast<J>(i)), 1.0f, 0.85f, 0.3f);
    m_point_vertices = kJointCount;

    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(v.size() * sizeof(V)), v.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(V), nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(V), reinterpret_cast<void*>(3 * sizeof(float)));
    m_dirty = false;
}

bool Viewport::on_render(const Glib::RefPtr<Gdk::GLContext>&) {
    glClearColor(0.16f, 0.16f, 0.18f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (!m_program) return true;
    if (m_dirty) upload();

    const int w = std::max(1, get_width()), h = std::max(1, get_height());
    const Mat4 mvp = camera(float(w) / float(h), float(m_skeleton.landmarks.crown));

    glEnable(GL_DEPTH_TEST);
    glUseProgram(m_program);
    glUniformMatrix4fv(glGetUniformLocation(m_program, "u_mvp"), 1, GL_FALSE, mvp.m);
    glBindVertexArray(m_vao);
    glDrawArrays(GL_LINES, 0, m_grid_vertices + m_line_vertices);
    glDrawArrays(GL_POINTS, m_grid_vertices + m_line_vertices, m_point_vertices);
    glBindVertexArray(0);
    glUseProgram(0);
    return true;
}

}  // namespace mannequin

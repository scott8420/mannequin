#pragma once
#include "core/Body.hpp"
#include "core/Skeleton.hpp"

#include <gtkmm/glarea.h>

// Viewport -- the GL view. Scaffold: draws the rest skeleton as lines and
// points, seen from the front with a 50 mm lens. M2 replaces this with the
// skinned mannequin mesh, an orbit camera and lighting.
namespace mannequin {

class Viewport : public Gtk::GLArea {
public:
    Viewport();
    void set_body(const BodyParams& body);

protected:
    void on_realize() override;
    void on_unrealize() override;
    bool on_render(const Glib::RefPtr<Gdk::GLContext>& context) override;

private:
    void upload();

    Skeleton m_skeleton;
    unsigned m_program = 0, m_vao = 0, m_vbo = 0;
    int m_line_vertices = 0, m_point_vertices = 0, m_grid_vertices = 0;
    bool m_dirty = true;
};

}  // namespace mannequin

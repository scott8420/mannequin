#pragma once
#include "core/Body.hpp"
#include "core/Camera.hpp"
#include "core/Mesh.hpp"
#include "core/Pose.hpp"
#include "core/Scene.hpp"
#include "core/Skeleton.hpp"

#include <gtkmm/glarea.h>
#include <sigc++/signal.h>

// Viewport -- the GL view: the skinned mannequin on a floor, one light, an
// orbit camera with a real lens.
//
// Camera controls (left button alone is kept free for picking in M3):
//   middle drag / Alt + left drag       orbit
//     + Shift                           pan
//     + Ctrl                            dolly
//   wheel                               dolly        Ctrl + wheel: lens
//   touchpad two-finger scroll          orbit        Shift: pan, Ctrl: dolly
//   pinch                               dolly
//   arrows                              orbit 5 deg  Shift: pan
//   + / -  (or Page Up / Page Down)     dolly
//   [ / ]                               lens down / up   Shift: dolly zoom
//   Home or F                           frame the figure
namespace mannequin {

class Viewport : public Gtk::GLArea {
public:
    Viewport();

    void set_body(const BodyParams& body);
    void set_pose(const Pose& pose);
    void frame_figure();

    double focal_mm() const { return m_camera.focal_mm; }
    void set_focal(double mm, bool keep_subject_size = false);
    sigc::signal<void(double)>& signal_focal_changed() { return m_focal_changed; }

protected:
    void on_realize() override;
    void on_unrealize() override;
    bool on_render(const Glib::RefPtr<Gdk::GLContext>& context) override;

private:
    enum class DragMode { None, Orbit, Pan, Dolly };

    void upload_mesh();
    void setup_controllers();
    double metres_per_pixel() const;
    void camera_changed();

    BodyParams m_body;
    Skeleton m_skeleton;
    Mesh m_mesh;
    Pose m_pose;
    Placement m_placement;
    Camera m_camera;
    Light m_light;
    double m_ambient = 0.25;
    bool m_framed = false;

    // Drag state.
    DragMode m_drag = DragMode::None;
    Camera m_drag_start;
    double m_zoom_start_distance = 0;

    unsigned m_body_program = 0, m_floor_program = 0;
    unsigned m_body_vao = 0, m_body_vbo = 0, m_body_ibo = 0;
    unsigned m_floor_vao = 0, m_floor_vbo = 0;
    int m_index_count = 0;
    bool m_mesh_dirty = true;

    sigc::signal<void(double)> m_focal_changed;
};

}  // namespace mannequin

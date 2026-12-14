#pragma once
#include "core/Body.hpp"
#include "core/Camera.hpp"
#include "core/Edit.hpp"
#include "core/IK.hpp"
#include "core/Mesh.hpp"
#include "core/Pose.hpp"
#include "core/Scene.hpp"
#include "core/Skeleton.hpp"

#include <gtkmm/glarea.h>
#include <gtkmm/gesturedrag.h>
#include <sigc++/signal.h>

#include <array>
#include <optional>

// Viewport -- the GL view: the skinned mannequin on a floor, one light, an
// orbit camera with a real lens, and posing.
//
// Posing (left button):
//   click a part                select its joint (Esc or a click on empty space clears)
//   drag a hand or foot         IK: the arm or leg follows
//   drag the pelvis             move the figure on the floor; Shift: raise or lower it, feet stay planted
//   drag any other part         swing it about the view direction
//   drag a ring                 turn the selected joint about that axis (red x flex, green twist,
//                               blue side, white the view direction); limits always apply
//   1 .. 9                      pose presets (signal_preset)
//
// Camera (left button alone is posing):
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

    // The figure being shown and posed. set_figure doesn't emit signal_edited.
    const Figure& figure() const { return m_figure; }
    void set_figure(const Figure& f);
    const Skeleton& skeleton() const { return m_skeleton; }
    const Mesh& mesh() const { return m_mesh; }

    int selected() const { return m_selected; }
    void set_selected(int joint);   // -1 clears

    void frame_figure();
    double focal_mm() const { return m_camera.focal_mm; }
    void set_focal(double mm, bool keep_subject_size = false);

    sigc::signal<void(double)>& signal_focal_changed() { return m_focal_changed; }
    // The user changed the figure in the view. `done` is true when a drag ends
    // (one undo step); false while it is still moving.
    sigc::signal<void(bool)>& signal_edited() { return m_edited; }
    sigc::signal<void(int)>& signal_selection_changed() { return m_selection_changed; }
    sigc::signal<void(int)>& signal_preset() { return m_preset; }  // 0-based, keys 1 .. 9

protected:
    void on_realize() override;
    void on_unrealize() override;
    bool on_render(const Glib::RefPtr<Gdk::GLContext>& context) override;

private:
    enum class CameraDrag { None, Orbit, Pan, Dolly };
    enum class PoseDrag { None, Click, Ring, Swing, IK, Move, Lift };

    struct Ring {
        Vec3 axis_figure;   // what rotate_joint takes
        Vec3 axis_world;
        double radius;      // metres
        float color[3];
    };

    void rebuild_mesh();
    void select(int joint);         // from a click: emits signal_selection_changed
    void upload_mesh();
    void setup_controllers();
    void setup_pose_drag(Gtk::GestureDrag& drag, double x, double y);
    void pose_drag_update(double dx, double dy);
    void pose_drag_end(double dx, double dy);

    double aspect() const;
    Vec3 to_ndc(double x, double y) const;           // widget pixels -> NDC (z = 0)
    std::array<double, 2> to_pixels(const Vec3& world) const;
    double metres_per_pixel() const;                  // at the camera target
    double metres_per_pixel_at(const Vec3& world) const;
    Ray ray_at(double x, double y) const;
    std::vector<Ring> rings() const;                  // for the selected joint
    int ring_at(double x, double y) const;            // -1 for none
    double screen_angle(double x, double y) const;    // around the selected joint, radians

    Figure m_figure;
    Skeleton m_skeleton;
    Mesh m_mesh;
    Camera m_camera;
    Light m_light;
    double m_ambient = 0.25;
    bool m_framed = false;
    int m_selected = -1;
    int m_hover_ring = -1;

    // Camera drag.
    CameraDrag m_camera_drag = CameraDrag::None;
    Camera m_drag_camera;
    double m_zoom_start_distance = 0;

    // Pose drag.
    PoseDrag m_pose_drag = PoseDrag::None;
    Figure m_drag_figure;          // the figure as it was when the drag began
    double m_drag_x = 0, m_drag_y = 0;
    double m_drag_angle = 0;       // the last pointer angle around the joint
    double m_drag_total = 0;       // turned so far, unwrapped
    Vec3 m_drag_axis{};            // figure frame
    int m_drag_joint = -1;
    Limb m_drag_limb = Limb::ArmL;
    Vec3 m_drag_pole{};            // figure frame
    Vec3 m_drag_end_world{};       // the dragged hand or foot, world
    Vec3 m_drag_grab_world{};      // where the pointer grabbed, world
    bool m_moved = false;

    unsigned m_body_program = 0, m_floor_program = 0, m_overlay_program = 0;
    unsigned m_body_vao = 0, m_body_vbo = 0, m_body_ibo = 0;
    unsigned m_floor_vao = 0, m_floor_vbo = 0;
    unsigned m_overlay_vao = 0, m_overlay_vbo = 0;
    int m_index_count = 0;
    bool m_mesh_dirty = true;

    sigc::signal<void(double)> m_focal_changed;
    sigc::signal<void(bool)> m_edited;
    sigc::signal<void(int)> m_selection_changed;
    sigc::signal<void(int)> m_preset;
};

}  // namespace mannequin

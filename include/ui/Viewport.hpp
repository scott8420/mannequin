#pragma once
#include "core/Body.hpp"
#include "core/Camera.hpp"
#include "core/Edit.hpp"
#include "core/IK.hpp"
#include "core/Lighting.hpp"
#include "core/Mesh.hpp"
#include "core/Pose.hpp"
#include "core/Scene.hpp"
#include "core/Skeleton.hpp"
#include "core/Storyboard.hpp"

#include <gtkmm/glarea.h>
#include <gtkmm/gesturedrag.h>
#include <gdkmm/texture.h>
#include <sigc++/signal.h>

#include <array>
#include <optional>

// Viewport -- the GL view: the skinned mannequin on a floor, up to four lights, an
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
//   F1 .. F7                            shot sizes (signal_shot_size)
//   Ctrl+1 .. 4 / Ctrl+0                front, side, back, top views / back to perspective
//   S                                   snapshot (signal_snapshot)
//   M                                   measure: click two points
namespace mannequin {

// What the view draws on top of the figure. Overlays never go into thumbnails.
struct Overlays {
    double frame_ratio = 0;     // frame guide width / height, 0 = off
    bool thirds = false;
    bool action_safe = false;
    bool title_safe = false;
    bool horizon = false;       // eye-level line (perspective only)
    bool vanishing = false;     // vanishing points of the floor grid
    bool grid = true;           // the floor grid
    bool ruler = false;         // head-unit ruler beside the figure
    bool landmarks = false;     // landmark levels across the figure
    bool boxes = false;         // the figure as boxes, for construction drawing
    int transfer = 0;           // drawing-transfer grid: square cells across the frame, 0 = off
    bool transfer_diagonals = false;
};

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

    // Storyboard camera.
    const Camera& camera() const { return m_camera; }
    void set_camera(const Camera& c);
    void frame_shot(ShotSize size, ShotHeight height, ShotFacing facing, bool dutch);
    void view_ortho(OrthoView v);
    void view_perspective();          // back to the camera before the last orthographic view
    const Overlays& overlays() const { return m_overlays; }
    void set_overlays(const Overlays& o);
    Rect guide_rect() const;          // the frame guide (or the whole view), NDC

    // Measuring: while on, clicks set the two ends; signal_measured reports.
    void set_measuring(bool on);
    bool measuring() const { return m_measuring; }

    // Lights (up to kMaxLights; the first that casts_shadow is the key) and
    // the render style. While light handles show, dragging one swings that
    // light around the figure (signal_lights_edited).
    struct Look {
        Style style = Style::Shaded;
        double line_weight = 1.5;           // pixels at 1x
        Vec3 line_color{0.08, 0.08, 0.10};  // sRGB
        int tones = 3;
    };
    const std::vector<Light>& lights() const { return m_lights; }
    double ambient() const { return m_ambient; }
    void set_lights(const std::vector<Light>& lights, double ambient);
    const Look& look() const { return m_look; }
    void set_look(const Look& look);
    void set_show_lights(bool on);
    Vec3 light_target() const;          // where lights aim: mid figure
    double stature() const { return m_skeleton.landmarks.crown; }

    // The current shot rendered off screen, `width` pixels wide, cropped to
    // the frame guide, without overlays. Null if GL isn't ready.
    Glib::RefPtr<Gdk::Texture> render_thumbnail(int width);
    // `cam` rendered off screen at w x h (clamped to what the GPU allows),
    // showing what `guide` frames in a view of `view_aspect`. Transparent: no
    // floor or background, only the figure (and its lines). For PNG export.
    Glib::RefPtr<Gdk::Texture> render_offscreen(const Camera& cam, double view_aspect, const Rect& guide, int w, int h,
                                                bool transparent, bool transfer_grid = false);
    int max_render_size();
    double view_aspect() const { return aspect(); }

    sigc::signal<void(double)>& signal_focal_changed() { return m_focal_changed; }
    // The user changed the figure in the view. `done` is true when a drag ends
    // (one undo step); false while it is still moving.
    sigc::signal<void(bool)>& signal_edited() { return m_edited; }
    sigc::signal<void(int)>& signal_selection_changed() { return m_selection_changed; }
    sigc::signal<void(int)>& signal_preset() { return m_preset; }  // 0-based, keys 1 .. 9
    sigc::signal<void(int)>& signal_shot_size() { return m_shot_size; }  // 0-based, F1 .. F7
    sigc::signal<void()>& signal_snapshot() { return m_snapshot; }
    sigc::signal<void(bool)>& signal_measuring() { return m_measuring_changed; }
    sigc::signal<void(const std::string&)>& signal_measured() { return m_measured; }
    // A one-line camera readout ("50 mm, camera 1.62 m, tilt -4 deg") when it changes.
    sigc::signal<void(const std::string&)>& signal_camera_info() { return m_camera_info; }
    sigc::signal<void()>& signal_lights_edited() { return m_lights_edited; }

protected:
    void on_realize() override;
    void on_unrealize() override;
    bool on_render(const Glib::RefPtr<Gdk::GLContext>& context) override;

private:
    enum class CameraDrag { None, Orbit, Pan, Dolly };
    enum class PoseDrag { None, Click, Ring, Swing, IK, Move, Lift, Light };

    struct Ring {
        Vec3 axis_figure;   // what rotate_joint takes
        Vec3 axis_world;
        double radius;      // metres
        float color[3];
    };

    void rebuild_mesh();
    void draw_scene(const Mat4& view_proj, const Vec3& eye);
    // Shadow map, scene and ink pass into `target` (w x h pixels).
    void render_image(unsigned target, int w, int h, const Mat4& view_proj, const Vec3& eye, double near_m,
                      double far_m, bool ortho);
    void draw_shadow_map();
    bool ensure_ink_targets(int w, int h);
    int light_at(double x, double y) const;
    bool light_handle(int i, Vec3& ndc) const;    // light handle under the pointer, -1 for none
    void build_overlays(std::vector<float>& v, const WorldPose& wp);
    void measure_click(double x, double y);
    void select(int joint);         // from a click: emits signal_selection_changed
    void upload_mesh();
    void upload(unsigned vao, unsigned vbo, unsigned ibo, const Mesh& mesh);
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
    std::vector<Light> m_lights;
    double m_ambient = 0.25;
    Look m_look;
    bool m_show_lights = false;
    int m_drag_light = -1;
    LightAngles m_drag_light_start;
    bool m_framed = false;
    Overlays m_overlays;
    Mesh m_box_mesh;
    Camera m_perspective;            // restored by view_perspective()
    bool m_measuring = false;
    std::vector<Vec3> m_measure_points;   // world, 0 .. 2
    std::string m_last_info;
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
    unsigned m_box_vao = 0, m_box_vbo = 0, m_box_ibo = 0;
    int m_box_index_count = 0;
    unsigned m_floor_vao = 0, m_floor_vbo = 0;
    unsigned m_overlay_vao = 0, m_overlay_vbo = 0;
    int m_index_count = 0;
    bool m_mesh_dirty = true;
    unsigned m_shadow_program = 0, m_ink_program = 0, m_ink_vao = 0;
    unsigned m_shadow_fbo = 0, m_shadow_tex = 0;
    unsigned m_ink_fbo = 0, m_ink_color = 0, m_ink_normal = 0, m_ink_depth = 0;
    int m_ink_w = 0, m_ink_h = 0;
    Mat4 m_shadow_mat;
    int m_shadow_light = -1;
    bool m_transparent = false;        // during a transparent export
    bool m_offscreen = false;          // during an export or thumbnail: no selection highlight
    double m_line_scale = 0;           // ink weight scale during an export, 0 = the view's           // index into m_lights, -1 for none this frame

    sigc::signal<void(double)> m_focal_changed;
    sigc::signal<void(bool)> m_edited;
    sigc::signal<void(int)> m_selection_changed;
    sigc::signal<void(int)> m_preset;
    sigc::signal<void(int)> m_shot_size;
    sigc::signal<void()> m_snapshot;
    sigc::signal<void(bool)> m_measuring_changed;
    sigc::signal<void(const std::string&)> m_measured;
    sigc::signal<void(const std::string&)> m_camera_info;
    sigc::signal<void()> m_lights_edited;
};

}  // namespace mannequin

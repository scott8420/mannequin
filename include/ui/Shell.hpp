#pragma once
#include "core/Body.hpp"
#include "core/Edit.hpp"
#include "core/Scene.hpp"
#include "ui/Viewport.hpp"

#include <gtkmm/adjustment.h>
#include <gtkmm/applicationwindow.h>
#include <gtkmm/box.h>
#include <gtkmm/button.h>
#include <gtkmm/dropdown.h>
#include <gtkmm/headerbar.h>
#include <gtkmm/label.h>
#include <gtkmm/listbox.h>
#include <gtkmm/menubutton.h>
#include <gtkmm/paned.h>
#include <gtkmm/scrolledwindow.h>
#include <gtkmm/spinbutton.h>
#include <gtkmm/stack.h>
#include <gtkmm/stackswitcher.h>
#include <gtkmm/checkbutton.h>
#include <gtkmm/overlay.h>
#include <gtkmm/togglebutton.h>
#include <gtkmm/colordialogbutton.h>

#include <array>
#include <filesystem>
#include <string>
#include <vector>

// Shell -- the main window: header bar (undo/redo, lens, frame, menu), a
// sidebar with pages Pose (pose presets, selected joint's angles, resets,
// mirror, joint list), Body (preset, sliders, proportion readout), Camera
// (shots, views, frame guides, overlays) and Light (lights, style), and the
// viewport. Owns the undo history of the figure.
namespace mannequin {

class Shell : public Gtk::ApplicationWindow {
public:
    Shell();
    void open_path(const std::filesystem::path& path);   // a .mannequin file (command line, file manager)

private:
    struct Slider {
        double BodyParams::*field;
        Glib::RefPtr<Gtk::Adjustment> adjustment;
    };

    Gtk::Widget& build_body_page();
    Gtk::Widget& build_pose_page();
    Gtk::Widget& build_camera_page();
    Gtk::Widget& build_shot_strip();
    Gtk::Widget& build_light_page();
    void rebuild_light_rows();     // one block per light, from the viewport's lights
    void sync_light_rows();        // angles after a drag in the view
    void apply_lights();           // widgets -> viewport
    void apply_look();
    void apply_light_preset(LightPreset p);

    // Document (Document.cpp): the scene as a whole, files, autosave, export.
    Scene current_scene() const;
    void load_scene(const Scene& scene);       // replaces everything; clears undo
    void mark_dirty();                         // and schedule an autosave
    void autosave_now();
    void restore_autosave();
    void update_title();
    void new_scene();
    void open_scene();
    void save_scene(bool ask_path);
    void write_scene(const std::filesystem::path& path);
    void import_pose();
    void export_pose();
    void import_figure();
    void export_figure();
    void export_png();
    // What an export renders: `width` pixels wide in the frame's shape, or,
    // with print_dpi > 0, print_w x print_h pixels in the paper's shape,
    // centred in the view, with the DPI written into the PNG.
    struct ExportSize {
        int width = 3840;
        int print_w = 0, print_h = 0, print_dpi = 0;
    };
    void export_png_to(const std::filesystem::path& target, bool all_shots, ExportSize size, bool transparent, bool grid);
    void regenerate_thumbs();
    std::string current_aspect_name() const;
    void select_aspect(const std::string& name);
    Rect guide_rect_for(const std::string& aspect) const;   // the frame guide dropdown, custom included
    void show_error(const std::string& heading, const std::string& detail);
    bool on_close_request() override;
    void apply_shot_preset();
    void apply_overlays();
    void snapshot();
    void rebuild_strip();
    void setup_actions();

    // Every change to the figure goes through here: shown, then one undo step
    // (or merged into the last one with the same key).
    void apply(const Figure& f, const std::string& merge_key = {});
    void undo();
    void redo();
    void sync_from_figure();       // sliders, angles, joint list, readout
    void sync_body_controls();
    void sync_pose_controls();
    void update_undo_buttons();

    void on_body_preset_changed();
    void on_slider_changed(double BodyParams::*field);
    void on_angle_changed();
    void on_selection_changed(int joint);
    void apply_pose_preset(int index);

    History<Figure> m_history;
    bool m_updating = false;

    Gtk::HeaderBar m_header;
    Gtk::Button m_undo, m_redo, m_frame;
    Gtk::MenuButton m_menu;
    Gtk::DropDown m_lens;
    Gtk::Paned m_paned{Gtk::Orientation::HORIZONTAL};
    Gtk::Box m_side{Gtk::Orientation::VERTICAL, 0};
    Gtk::StackSwitcher m_switcher;
    Gtk::Stack m_stack;

    // Body page.
    Gtk::DropDown m_preset;
    Gtk::DropDown m_body_style;   // wooden mannequin / action figure
    Gtk::Label m_facts;
    std::vector<Slider> m_sliders;

    // Pose page.
    Gtk::Label m_joint_name;
    std::array<Gtk::SpinButton, 3> m_angle;
    std::array<Gtk::Label, 3> m_angle_label;
    Gtk::ListBox m_joint_list;
    std::vector<Gtk::Label*> m_joint_rows;

    // Camera page.
    Gtk::DropDown m_shot_size, m_shot_height, m_shot_facing, m_frame_aspect;
    Gtk::CheckButton m_dutch;
    Gtk::SpinButton m_custom_ratio;
    Gtk::CheckButton m_thirds, m_action_safe, m_title_safe, m_horizon, m_vanishing, m_grid, m_ruler, m_landmarks, m_boxes;
    Gtk::ToggleButton m_measure;
    Gtk::DropDown m_transfer;
    Gtk::SpinButton m_transfer_custom;
    Gtk::CheckButton m_transfer_diagonals;

    // Light page.
    struct LightRow {
        Gtk::CheckButton* on = nullptr;
        Gtk::ColorDialogButton* color = nullptr;
        Glib::RefPtr<Gtk::Adjustment> intensity, softness, azimuth, elevation;
    };
    Glib::RefPtr<Gtk::Adjustment> m_ambient;
    Gtk::Box m_light_rows{Gtk::Orientation::VERTICAL, 10};
    std::vector<LightRow> m_light_widgets;
    Gtk::Button m_add_light;
    Gtk::DropDown m_style;
    Gtk::SpinButton m_line_weight, m_tones;
    Gtk::ColorDialogButton m_line_color;
    bool m_light_sync = false;
    Gtk::ScrolledWindow* m_light_scroll = nullptr;

    // View column: viewport with readouts, shot strip.
    Gtk::Box m_view_column{Gtk::Orientation::VERTICAL, 0};
    Gtk::Overlay m_view_overlay;
    Gtk::Label m_camera_info, m_measure_info;
    Gtk::Box m_strip{Gtk::Orientation::HORIZONTAL, 6};
    std::vector<Shot> m_shots;
    std::vector<Glib::RefPtr<Gdk::Texture>> m_thumbs;
    int m_next_shot = 0;

    std::filesystem::path m_file;              // empty: untitled
    bool m_dirty = false;
    bool m_loading = false;
    sigc::connection m_autosave;

    Viewport m_viewport;
};

}  // namespace mannequin

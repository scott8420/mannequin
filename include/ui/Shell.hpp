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

#include <array>
#include <string>
#include <vector>

// Shell -- the main window: header bar (undo/redo, lens, frame, menu), a
// sidebar with two pages, Body (preset, sliders, proportion readout) and Pose
// (pose presets, selected joint's angles, resets, mirror, joint list), and
// the viewport. Owns the undo history of the figure.
namespace mannequin {

class Shell : public Gtk::ApplicationWindow {
public:
    Shell();

private:
    struct Slider {
        double BodyParams::*field;
        Glib::RefPtr<Gtk::Adjustment> adjustment;
    };

    Gtk::Widget& build_body_page();
    Gtk::Widget& build_pose_page();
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
    Gtk::Label m_facts;
    std::vector<Slider> m_sliders;

    // Pose page.
    Gtk::Label m_joint_name;
    std::array<Gtk::SpinButton, 3> m_angle;
    std::array<Gtk::Label, 3> m_angle_label;
    Gtk::ListBox m_joint_list;
    std::vector<Gtk::Label*> m_joint_rows;

    Viewport m_viewport;
};

}  // namespace mannequin

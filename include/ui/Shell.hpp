#pragma once
#include "core/Body.hpp"
#include "ui/Viewport.hpp"

#include <gtkmm/adjustment.h>
#include <gtkmm/applicationwindow.h>
#include <gtkmm/box.h>
#include <gtkmm/button.h>
#include <gtkmm/dropdown.h>
#include <gtkmm/headerbar.h>
#include <gtkmm/label.h>
#include <gtkmm/menubutton.h>
#include <gtkmm/paned.h>
#include <gtkmm/scrolledwindow.h>

#include <vector>

// Shell -- the main window: header bar (lens, frame, menu), body sidebar
// (preset, sliders, proportion readout), viewport. M3 adds the pose panel.
namespace mannequin {

class Shell : public Gtk::ApplicationWindow {
public:
    Shell();

private:
    struct Slider {
        double BodyParams::*field;
        Glib::RefPtr<Gtk::Adjustment> adjustment;
    };

    void build_sidebar();
    void on_preset_changed();
    void on_slider_changed();
    void apply_body(bool reframe);

    BodyParams m_body;
    bool m_updating = false;

    Gtk::HeaderBar m_header;
    Gtk::MenuButton m_menu;
    Gtk::DropDown m_lens;
    Gtk::Button m_frame;
    Gtk::Paned m_paned{Gtk::Orientation::HORIZONTAL};
    Gtk::ScrolledWindow m_scroll;
    Gtk::Box m_sidebar{Gtk::Orientation::VERTICAL, 12};
    Gtk::DropDown m_preset;
    Gtk::Button m_reset;
    Gtk::Label m_facts;
    std::vector<Slider> m_sliders;
    Viewport m_viewport;
};

}  // namespace mannequin

#pragma once
#include "ui/Viewport.hpp"

#include <gtkmm/applicationwindow.h>
#include <gtkmm/box.h>
#include <gtkmm/dropdown.h>
#include <gtkmm/headerbar.h>
#include <gtkmm/label.h>
#include <gtkmm/menubutton.h>
#include <gtkmm/paned.h>

// Shell -- the main window: header bar, body sidebar, viewport.
// M2 grows the sidebar into the body panel (sliders); M3 adds the pose panel.
namespace mannequin {

class Shell : public Gtk::ApplicationWindow {
public:
    Shell();

private:
    void on_preset_changed();

    Gtk::HeaderBar m_header;
    Gtk::MenuButton m_menu;
    Gtk::Paned m_paned{Gtk::Orientation::HORIZONTAL};
    Gtk::Box m_sidebar{Gtk::Orientation::VERTICAL, 12};
    Gtk::DropDown m_preset;
    Gtk::Label m_facts;
    Viewport m_viewport;
};

}  // namespace mannequin

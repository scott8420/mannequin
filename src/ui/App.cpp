#include "ui/App.hpp"
#include "ui/Shell.hpp"
#include "ui/Timing.hpp"

#include <adwaita.h>

#ifndef MANNEQUIN_VERSION
#define MANNEQUIN_VERSION "0.0.0"
#endif

namespace mannequin {

Glib::RefPtr<App> App::create() { return Glib::make_refptr_for_instance(new App()); }

App::App() : Gtk::Application("io.github.scott8420.Mannequin", Gio::Application::Flags::HANDLES_OPEN) {}

void App::on_startup() {
    startup_mark("application registered");
    Gtk::Application::on_startup();
    startup_mark("GTK started");
    adw_init();
    startup_mark("libadwaita started");   // stylesheet + light/dark from the desktop, before any window

    add_action("about", sigc::mem_fun(*this, &App::show_about));
    // Quit closes the window first, so it gets to autosave.
    add_action("quit", [this] {
        if (m_shell) m_shell->close();
        else quit();
    });
    set_accel_for_action("app.quit", "<Control>q");
    set_accels_for_action("win.undo", {"<Control>z"});
    set_accels_for_action("win.redo", {"<Control><Shift>z", "<Control>y"});
    set_accels_for_action("win.mirror", {"<Control>m"});
    set_accels_for_action("win.new", {"<Control>n"});
    set_accels_for_action("win.open", {"<Control>o"});
    set_accels_for_action("win.save", {"<Control>s"});
    set_accels_for_action("win.save-as", {"<Control><Shift>s"});
    set_accels_for_action("win.export-png", {"<Control>e"});
}

void App::on_activate() {
    if (!m_shell) {
        Gtk::Window::set_default_icon_name("io.github.scott8420.Mannequin");
        m_shell = new Shell();
        startup_mark("window built");
        add_window(*m_shell);
    }
    m_shell->present();
    startup_mark("window presented");
}

// `mannequin scene.mannequin` (or opening one from the file manager).
void App::on_open(const type_vec_files& files, const Glib::ustring&) {
    on_activate();
    if (!files.empty() && files.front()->get_path().size()) m_shell->open_path(files.front()->get_path());
}

void App::show_about() {
    AdwDialog* d = adw_about_dialog_new();
    auto* a = ADW_ABOUT_DIALOG(d);
    adw_about_dialog_set_application_name(a, "Mannequin");
    adw_about_dialog_set_application_icon(a, "io.github.scott8420.Mannequin");
    adw_about_dialog_set_version(a, MANNEQUIN_VERSION);
    adw_about_dialog_set_developer_name(a, "Scott");
    adw_about_dialog_set_comments(a, "A 3D posing mannequin for figure drawing, storyboards and layout.");
    adw_about_dialog_set_website(a, "https://github.com/scott8420/mannequin");
    adw_about_dialog_set_license_type(a, GTK_LICENSE_MIT_X11);
    adw_dialog_present(d, m_shell ? GTK_WIDGET(m_shell->gobj()) : nullptr);
}

}  // namespace mannequin

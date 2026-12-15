#pragma once
#include <gtkmm/application.h>

// App -- the Gtk::Application. Initialises libadwaita (which also follows the
// desktop's light/dark preference), registers app actions, builds the Shell.
namespace mannequin {

class Shell;

class App : public Gtk::Application {
public:
    static Glib::RefPtr<App> create();

protected:
    App();
    void on_startup() override;
    void on_activate() override;
    void on_open(const type_vec_files& files, const Glib::ustring& hint) override;

private:
    void show_about();
    Shell* m_shell = nullptr;   // owned by the application via add_window
};

}  // namespace mannequin

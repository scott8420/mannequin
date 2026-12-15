#pragma once
#include <gtkmm/box.h>
#include <gtkmm/label.h>
#include <gtkmm/progressbar.h>
#include <gtkmm/window.h>

#include <chrono>
#include <memory>
#include <string>

// Progress -- a progress dialog for long work done in steps on the main
// thread (opening a scene, rendering thumbnails, exporting shots). It appears
// only once the work has taken longer than `delay`, so quick jobs never flash
// it, and lets the window redraw between steps. Closed when destroyed.
namespace mannequin {

class Progress {
public:
    Progress(Gtk::Window& parent, std::string title, std::chrono::milliseconds delay = std::chrono::milliseconds(400));
    ~Progress();
    Progress(const Progress&) = delete;
    Progress& operator=(const Progress&) = delete;

    // fraction 0..1 of the whole job; text says what is happening now.
    void step(double fraction, const std::string& text);

private:
    Gtk::Window& m_parent;
    std::string m_title;
    std::chrono::steady_clock::time_point m_start;
    std::chrono::milliseconds m_delay;
    std::unique_ptr<Gtk::Window> m_window;
    Gtk::Label* m_label = nullptr;
    Gtk::ProgressBar* m_bar = nullptr;
};

}  // namespace mannequin

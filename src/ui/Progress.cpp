#include "ui/Progress.hpp"

#include <glib.h>

#include <algorithm>

namespace mannequin {

Progress::Progress(Gtk::Window& parent, std::string title, std::chrono::milliseconds delay)
    : m_parent(parent), m_title(std::move(title)), m_start(std::chrono::steady_clock::now()), m_delay(delay) {}

Progress::~Progress() {
    if (m_window) m_window->close();
}

void Progress::step(double fraction, const std::string& text) {
    if (!m_window) {
        if (std::chrono::steady_clock::now() - m_start < m_delay) return;
        m_window = std::make_unique<Gtk::Window>();
        m_window->set_title(m_title);
        m_window->set_transient_for(m_parent);
        m_window->set_modal(true);
        m_window->set_resizable(false);
        m_window->set_deletable(false);
        m_window->set_default_size(360, -1);
        auto* box = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::VERTICAL, 10);
        box->set_margin(18);
        m_label = Gtk::make_managed<Gtk::Label>();
        m_label->set_xalign(0);
        m_bar = Gtk::make_managed<Gtk::ProgressBar>();
        box->append(*m_label);
        box->append(*m_bar);
        m_window->set_child(*box);
        m_window->present();
    }
    m_label->set_text(text);
    m_bar->set_fraction(std::clamp(fraction, 0.0, 1.0));
    // Let the dialog (and the window behind it) draw before the next step.
    for (int i = 0; i < 50 && g_main_context_pending(nullptr); ++i) g_main_context_iteration(nullptr, FALSE);
}

}  // namespace mannequin

// Shell's document side: the scene as a whole, .mannequin files, continuous
// autosave, pose and figure import/export, and PNG export.
#include "ui/Shell.hpp"
#include "core/Files.hpp"
#include "ui/Progress.hpp"

#include <adwaita.h>
#include <giomm/file.h>
#include <glibmm/main.h>
#include <glibmm/miscutils.h>
#include <gtkmm/checkbutton.h>
#include <gtkmm/filedialog.h>
#include <gtkmm/filefilter.h>
#include <gtkmm/grid.h>
#include <gtkmm/window.h>

#include <algorithm>
#include <cmath>
#include <format>
#include <sstream>

namespace mannequin {
namespace fs = std::filesystem;

namespace {

fs::path data_dir() { return fs::path(Glib::get_user_data_dir()) / "mannequin"; }
fs::path autosave_path() { return data_dir() / "autosave.mannequin"; }
fs::path autosave_name_path() { return data_dir() / "autosave.path"; }   // the file the autosave belongs to

Glib::RefPtr<Gtk::FileDialog> file_dialog(const std::string& title, const char* filter_name, const char* pattern) {
    auto d = Gtk::FileDialog::create();
    d->set_title(title);
    d->set_modal(true);
    auto filters = Gio::ListStore<Gtk::FileFilter>::create();
    auto f = Gtk::FileFilter::create();
    f->set_name(filter_name);
    f->add_pattern(pattern);
    filters->append(f);
    d->set_filters(filters);
    d->set_default_filter(f);
    return d;
}

fs::path with_extension(fs::path p, const char* ext) {
    if (p.extension() != ext) p += ext;
    return p;
}

// A file name from a shot name: letters, digits, - and _ only.
std::string safe_name(const std::string& s) {
    std::string out;
    for (char c : s) out += (std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_') ? c : '_';
    return out.empty() ? "shot" : out;
}

}  // namespace

// ── The scene ───────────────────────────────────────────────────────────────

std::string Shell::current_aspect_name() const {
    const unsigned i = m_frame_aspect.get_selected();
    if (i < std::size(kFrameAspects)) return std::string(kFrameAspects[i].name);
    return aspect_name(m_custom_ratio.get_value());
}

void Shell::select_aspect(const std::string& name) {
    for (unsigned k = 0; k < std::size(kFrameAspects); ++k)
        if (kFrameAspects[k].name == name) {
            m_frame_aspect.set_selected(k);
            return;
        }
    const double r = aspect_ratio(name);
    if (r > 0) {
        m_custom_ratio.set_value(r);
        m_frame_aspect.set_selected(std::size(kFrameAspects));   // Custom
    } else {
        m_frame_aspect.set_selected(0);
    }
}

Scene Shell::current_scene() const {
    Scene s;
    s.figures = {m_viewport.figure()};
    s.lights = m_viewport.lights();
    s.ambient = m_viewport.ambient();
    const Viewport::Look& look = m_viewport.look();
    s.style = look.style;
    s.line_weight = look.line_weight;
    s.line_color = look.line_color;
    s.tones = look.tones;
    s.shots = m_shots;
    s.view = shot_from_camera(m_viewport.camera(), "", current_aspect_name());
    return s;
}

void Shell::load_scene(const Scene& scene) {
    m_loading = true;
    const Scene defaults = default_scene();
    const Figure f = scene.figures.empty() ? defaults.figures.front() : scene.figures.front();
    m_history = History<Figure>(f);
    m_viewport.set_figure(f);
    m_viewport.set_selected(-1);

    m_viewport.set_lights(scene.lights, scene.ambient);
    m_light_sync = true;
    m_ambient->set_value(scene.ambient);
    m_light_sync = false;
    rebuild_light_rows();

    m_style.set_selected(static_cast<unsigned>(scene.style));
    m_line_weight.set_value(scene.line_weight);
    Gdk::RGBA c;
    c.set_rgba(scene.line_color.x, scene.line_color.y, scene.line_color.z, 1);
    m_line_color.set_rgba(c);
    m_tones.set_value(scene.tones);
    apply_look();

    if (scene.view) {
        select_aspect(scene.view->aspect);
        m_viewport.set_camera(camera_from_shot(*scene.view));
    } else {
        m_viewport.frame_figure();
    }

    m_shots = scene.shots;
    m_next_shot = int(m_shots.size());
    regenerate_thumbs();

    sync_from_figure();
    on_selection_changed(-1);
    update_undo_buttons();
    m_loading = false;
    m_dirty = false;
    update_title();
}

// Thumbnails need the GL context: render them once the view is up.
void Shell::regenerate_thumbs() {
    m_thumbs.assign(m_shots.size(), {});
    rebuild_strip();
    if (m_shots.empty()) return;
    Glib::signal_idle().connect_once([this] {
        if (!m_viewport.get_realized()) return regenerate_thumbs();
        Progress progress(*this, "Opening");
        for (std::size_t i = 0; i < m_shots.size() && i < m_thumbs.size(); ++i) {
            progress.step(double(i) / m_shots.size(), std::format("Drawing shot {} ({} of {})", m_shots[i].name, i + 1,
                                                                    m_shots.size()));
            const double ratio = aspect_ratio(m_shots[i].aspect);
            const Rect fr = frame_rect(m_viewport.view_aspect(), ratio);
            const double frame_aspect = m_viewport.view_aspect() * (fr.x1 - fr.x0) / (fr.y1 - fr.y0);
            m_thumbs[i] = m_viewport.render_offscreen(camera_from_shot(m_shots[i]), m_viewport.view_aspect(), fr, 300,
                                                      std::max(16, int(std::lround(300 / frame_aspect))), false);
        }
        rebuild_strip();
    });
}

void Shell::update_title() {
    const std::string name = m_file.empty() ? "Untitled" : m_file.filename().string();
    set_title(std::format("{}{} – Mannequin", m_dirty ? "• " : "", name));
}

// ── Autosave ────────────────────────────────────────────────────────────────

void Shell::mark_dirty() {
    if (m_loading) return;
    if (!m_dirty) {
        m_dirty = true;
        update_title();
    }
    // Two seconds after the last change.
    m_autosave.disconnect();
    m_autosave = Glib::signal_timeout().connect_seconds(
        [this] {
            autosave_now();
            return false;
        },
        2);
}

void Shell::autosave_now() {
    m_autosave.disconnect();
    try {
        fs::create_directories(data_dir());
        write_text(autosave_path(), scene_to_json(current_scene()));
        write_text(autosave_name_path(), std::format("{}\n{}\n", m_file.string(), m_dirty ? "dirty" : "clean"));
    } catch (const std::exception& e) {
        g_warning("autosave failed: %s", e.what());
    }
}

void Shell::restore_autosave() {
    std::error_code ec;
    if (!fs::exists(autosave_path(), ec)) return;
    try {
        const Scene s = scene_from_json(read_text(autosave_path()));
        std::string file, state;
        if (fs::exists(autosave_name_path(), ec)) {
            std::istringstream in(read_text(autosave_name_path()));
            std::getline(in, file);
            std::getline(in, state);
        }
        load_scene(s);
        m_file = file;
        m_dirty = state == "dirty";
        update_title();
    } catch (const std::exception& e) {
        g_warning("autosave not restored: %s", e.what());   // a fresh scene instead
    }
}

bool Shell::on_close_request() {
    autosave_now();
    return Gtk::ApplicationWindow::on_close_request();
}

// ── Files ───────────────────────────────────────────────────────────────────

void Shell::show_error(const std::string& heading, const std::string& detail) {
    AdwDialog* d = adw_alert_dialog_new(heading.c_str(), detail.c_str());
    adw_alert_dialog_add_response(ADW_ALERT_DIALOG(d), "ok", "OK");
    adw_dialog_present(d, GTK_WIDGET(gobj()));
}

void Shell::new_scene() {
    Scene s = default_scene();
    Figure& f = s.figures.front();
    const Skeleton sk = build_rest_skeleton(f.body);
    const Mesh m = build_mannequin_mesh(sk, f.body);
    f.pose = pose_preset(sk, m, PosePreset::Standing);
    m_file.clear();
    load_scene(s);
    autosave_now();
}

void Shell::open_scene() {
    auto d = file_dialog("Open Scene", "Mannequin scenes", "*.mannequin");
    d->open(*this, [this, d](const Glib::RefPtr<Gio::AsyncResult>& r) {
        Glib::RefPtr<Gio::File> file;
        try {
            file = d->open_finish(r);
        } catch (const Glib::Error&) {
            return;   // cancelled
        }
        open_path(file->get_path());
    });
}

void Shell::open_path(const fs::path& path) {
    try {
        Progress progress(*this, "Opening");
        progress.step(0, "Reading " + path.filename().string());
        const Scene s = scene_from_json(read_text(path));
        progress.step(0.5, "Building the figure");
        m_file = path;
        load_scene(s);
        autosave_now();
    } catch (const std::exception& e) {
        show_error("Couldn't open the scene", e.what());
    }
}

void Shell::write_scene(const fs::path& path) {
    try {
        write_text(path, scene_to_json(current_scene()));
        m_file = path;
        m_dirty = false;
        update_title();
        autosave_now();
    } catch (const std::exception& e) {
        show_error("Couldn't save the scene", e.what());
    }
}

void Shell::save_scene(bool ask_path) {
    if (!ask_path && !m_file.empty()) return write_scene(m_file);
    auto d = file_dialog("Save Scene", "Mannequin scenes", "*.mannequin");
    d->set_initial_name(m_file.empty() ? "Untitled.mannequin" : m_file.filename().string());
    d->save(*this, [this, d](const Glib::RefPtr<Gio::AsyncResult>& r) {
        try {
            write_scene(with_extension(d->save_finish(r)->get_path(), ".mannequin"));
        } catch (const Glib::Error&) {
        }
    });
}

void Shell::import_pose() {
    auto d = file_dialog("Import Pose", "Poses", "*.pose");
    d->open(*this, [this, d](const Glib::RefPtr<Gio::AsyncResult>& r) {
        Glib::RefPtr<Gio::File> file;
        try {
            file = d->open_finish(r);
        } catch (const Glib::Error&) {
            return;
        }
        try {
            Figure f = m_history.current();
            const Pose p = pose_from_json(m_viewport.skeleton(), read_text(file->get_path()));
            f.pose = p;
            apply(f);   // one undo step
        } catch (const std::exception& e) {
            show_error("Couldn't import the pose", e.what());
        }
    });
}

void Shell::export_pose() {
    auto d = file_dialog("Export Pose", "Poses", "*.pose");
    d->set_initial_name("pose.pose");
    d->save(*this, [this, d](const Glib::RefPtr<Gio::AsyncResult>& r) {
        try {
            const fs::path path = with_extension(d->save_finish(r)->get_path(), ".pose");
            try {
                write_text(path, pose_to_json(m_viewport.skeleton(), m_viewport.figure().pose));
            } catch (const std::exception& e) {
                show_error("Couldn't export the pose", e.what());
            }
        } catch (const Glib::Error&) {
        }
    });
}

void Shell::import_figure() {
    auto d = file_dialog("Import Figure", "Figures", "*.figure");
    d->open(*this, [this, d](const Glib::RefPtr<Gio::AsyncResult>& r) {
        Glib::RefPtr<Gio::File> file;
        try {
            file = d->open_finish(r);
        } catch (const Glib::Error&) {
            return;
        }
        try {
            Figure f = m_history.current();
            f.body = figure_from_json(read_text(file->get_path()));
            apply(f);
        } catch (const std::exception& e) {
            show_error("Couldn't import the figure", e.what());
        }
    });
}

void Shell::export_figure() {
    auto d = file_dialog("Export Figure", "Figures", "*.figure");
    d->set_initial_name("figure.figure");
    d->save(*this, [this, d](const Glib::RefPtr<Gio::AsyncResult>& r) {
        try {
            const fs::path path = with_extension(d->save_finish(r)->get_path(), ".figure");
            try {
                write_text(path, figure_to_json(m_viewport.figure().body));
            } catch (const std::exception& e) {
                show_error("Couldn't export the figure", e.what());
            }
        } catch (const Glib::Error&) {
        }
    });
}

// ── PNG export ──────────────────────────────────────────────────────────────

void Shell::export_png() {
    // A small dialog: what, how wide, transparent; then where.
    auto* win = new Gtk::Window();
    win->set_title("Export PNG");
    win->set_transient_for(*this);
    win->set_modal(true);
    win->set_resizable(false);
    win->set_hide_on_close(true);

    auto* box = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::VERTICAL, 12);
    box->set_margin(18);
    auto* current = Gtk::make_managed<Gtk::CheckButton>("This view (inside the frame guide)");
    auto* all = Gtk::make_managed<Gtk::CheckButton>(std::format("All saved shots ({})", m_shots.size()));
    all->set_group(*current);
    current->set_active(true);
    all->set_sensitive(!m_shots.empty());
    box->append(*current);
    box->append(*all);

    auto* grid = Gtk::make_managed<Gtk::Grid>();
    grid->set_row_spacing(6);
    grid->set_column_spacing(12);
    const int limit = m_viewport.max_render_size();
    auto* width = Gtk::make_managed<Gtk::SpinButton>(Gtk::Adjustment::create(std::min(3840, limit), 64, limit, 1, 100, 0));
    width->set_hexpand(true);
    auto* size_note = Gtk::make_managed<Gtk::Label>();
    size_note->add_css_class("dim-label");
    size_note->set_xalign(0);
    auto update_note = [this, width, size_note, current] {
        const Rect fr = guide_rect_for(current_aspect_name());
        const double a = m_viewport.view_aspect() * (fr.x1 - fr.x0) / (fr.y1 - fr.y0);
        const int w = width->get_value_as_int();
        size_note->set_text(current->get_active() ? std::format("{} × {} pixels", w, std::max(1, int(std::lround(w / a))))
                                                  : "Each shot keeps its own frame shape");
    };
    width->signal_value_changed().connect(update_note);
    current->signal_toggled().connect(update_note);
    update_note();
    auto* wl = Gtk::make_managed<Gtk::Label>("Width");
    wl->set_xalign(0);
    grid->attach(*wl, 0, 0);
    grid->attach(*width, 1, 0);
    grid->attach(*size_note, 1, 1);
    box->append(*grid);
    auto* transparent = Gtk::make_managed<Gtk::CheckButton>("Transparent background (figure only)");
    box->append(*transparent);
    auto* grid_on = Gtk::make_managed<Gtk::CheckButton>("Include the transfer grid");
    grid_on->set_active(m_viewport.overlays().transfer > 0);
    grid_on->set_sensitive(m_viewport.overlays().transfer > 0);
    box->append(*grid_on);

    auto* buttons = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
    buttons->set_halign(Gtk::Align::END);
    auto* cancel = Gtk::make_managed<Gtk::Button>("Cancel");
    auto* go = Gtk::make_managed<Gtk::Button>("Export…");
    go->add_css_class("suggested-action");
    buttons->append(*cancel);
    buttons->append(*go);
    box->append(*buttons);
    win->set_child(*box);

    cancel->signal_clicked().connect([win] { win->close(); });
    win->signal_hide().connect([win] { Glib::signal_idle().connect_once([win] { delete win; }); });
    go->signal_clicked().connect([this, win, all, width, transparent, grid_on] {
        const bool every = all->get_active();
        const int w = width->get_value_as_int();
        const bool clear = transparent->get_active();
        const bool grid = grid_on->get_active();
        win->close();
        if (every) {
            auto d = Gtk::FileDialog::create();
            d->set_title("Export All Shots To");
            d->select_folder(*this, [this, d, w, clear, grid](const Glib::RefPtr<Gio::AsyncResult>& r) {
                try {
                    export_png_to(d->select_folder_finish(r)->get_path(), true, w, clear, grid);
                } catch (const Glib::Error&) {
                }
            });
        } else {
            auto d = file_dialog("Export PNG", "PNG images", "*.png");
            d->set_initial_name(m_file.empty() ? "mannequin.png" : m_file.stem().string() + ".png");
            d->save(*this, [this, d, w, clear, grid](const Glib::RefPtr<Gio::AsyncResult>& r) {
                try {
                    export_png_to(with_extension(d->save_finish(r)->get_path(), ".png"), false, w, clear, grid);
                } catch (const Glib::Error&) {
                }
            });
        }
    });
    win->present();
}

Rect Shell::guide_rect_for(const std::string& aspect) const {
    return frame_rect(m_viewport.view_aspect(), aspect_ratio(aspect));
}

void Shell::export_png_to(const fs::path& target, bool all_shots, int width, bool transparent, bool grid) {
    auto render = [&](const Camera& cam, const std::string& aspect, const fs::path& path) {
        const Rect fr = guide_rect_for(aspect);
        const double a = m_viewport.view_aspect() * (fr.x1 - fr.x0) / (fr.y1 - fr.y0);
        const int h = std::max(1, int(std::lround(width / a)));
        auto tex = m_viewport.render_offscreen(cam, m_viewport.view_aspect(), fr, width, h, transparent, grid);
        if (!tex) throw std::runtime_error("the view isn't ready to render");
        if (!tex->save_to_png(path.string())) throw std::runtime_error("couldn't write " + path.string());
    };
    Progress progress(*this, "Exporting");
    try {
        if (!all_shots) {
            progress.step(0, "Rendering " + target.filename().string());
            render(m_viewport.camera(), current_aspect_name(), target);
        } else {
            for (std::size_t i = 0; i < m_shots.size(); ++i) {
                const Shot& s = m_shots[i];
                progress.step(double(i) / m_shots.size(),
                              std::format("Shot {} ({} of {})", s.name, i + 1, m_shots.size()));
                render(camera_from_shot(s), s.aspect, target / (safe_name(s.name) + ".png"));
            }
        }
    } catch (const std::exception& e) {
        show_error("Couldn't export", e.what());
    }
}

}  // namespace mannequin

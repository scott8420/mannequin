#include "ui/Shell.hpp"
#include "core/Skeleton.hpp"

#include <giomm/menu.h>
#include <gtkmm/grid.h>
#include <gtkmm/scale.h>
#include <gtkmm/stringlist.h>

#include <cmath>
#include <format>

namespace mannequin {
namespace {

constexpr Preset kPresets[] = {Preset::AdultMale, Preset::AdultFemale, Preset::Child6,
                               Preset::Teen14,    Preset::HeroMale,    Preset::HeroFemale, Preset::Elderly};
constexpr double kLenses[] = {18, 24, 28, 35, 50, 85, 135, 200};

// The v1 sliders: realistic ranges (the v2 Exaggerate switch lifts them).
struct SliderSpec {
    const char* label;
    double BodyParams::*field;
    double min, max, step;
    int digits;
};
constexpr SliderSpec kSliderSpecs[] = {
    {"Height (cm)",     &BodyParams::stature_cm, 70, 220, 1, 0},
    {"Heads tall",      &BodyParams::heads,      3.5, 10, 0.05, 2},
    {"Age",             &BodyParams::age,        1, 90, 1, 0},
    {"Build",           &BodyParams::build,      0, 1, 0.01, 2},
    {"Mass",            &BodyParams::mass,       0, 1, 0.01, 2},
    {"Leg length",      &BodyParams::legs,       0.85, 1.15, 0.01, 2},
    {"Arm length",      &BodyParams::arms,       0.9, 1.1, 0.01, 2},
    {"Neck length",     &BodyParams::neck,       0.6, 1.5, 0.01, 2},
    {"Shoulder width",  &BodyParams::shoulders,  0.8, 1.3, 0.01, 2},
    {"Hip width",       &BodyParams::hips,       0.8, 1.25, 0.01, 2},
};

int lens_index(double mm) {
    int best = 0;
    for (int i = 0; i < int(std::size(kLenses)); ++i)
        if (std::fabs(kLenses[i] - mm) < std::fabs(kLenses[best] - mm)) best = i;
    return best;
}

}  // namespace

Shell::Shell() {
    set_title("Mannequin");
    set_default_size(1200, 800);

    // Header bar: lens, frame, main menu.
    auto menu = Gio::Menu::create();
    menu->append("About Mannequin", "app.about");
    menu->append("Quit", "app.quit");
    m_menu.set_icon_name("open-menu-symbolic");
    m_menu.set_menu_model(menu);
    m_menu.set_tooltip_text("Main menu");
    m_header.pack_end(m_menu);

    std::vector<Glib::ustring> lenses;
    for (double l : kLenses) lenses.emplace_back(std::format("{:.0f} mm", l));
    m_lens.set_model(Gtk::StringList::create(lenses));
    m_lens.set_tooltip_text("Lens focal length ([ and ], Shift for a dolly zoom)");
    m_lens.set_selected(lens_index(m_viewport.focal_mm()));
    m_lens.property_selected().signal_changed().connect([this] {
        if (m_updating) return;
        m_viewport.set_focal(kLenses[std::min<unsigned>(m_lens.get_selected(), std::size(kLenses) - 1)]);
    });
    m_viewport.signal_focal_changed().connect([this](double mm) {
        m_updating = true;
        m_lens.set_selected(lens_index(mm));
        m_updating = false;
    });
    m_header.pack_start(m_lens);

    m_frame.set_icon_name("zoom-fit-best-symbolic");
    m_frame.set_tooltip_text("Frame the figure (Home)");
    m_frame.signal_clicked().connect([this] { m_viewport.frame_figure(); });
    m_header.pack_start(m_frame);
    set_titlebar(m_header);

    build_sidebar();

    m_scroll.set_child(m_sidebar);
    m_scroll.set_policy(Gtk::PolicyType::NEVER, Gtk::PolicyType::AUTOMATIC);
    m_scroll.set_size_request(280, -1);
    m_viewport.set_hexpand(true);
    m_viewport.set_vexpand(true);
    m_paned.set_start_child(m_scroll);
    m_paned.set_end_child(m_viewport);
    m_paned.set_resize_start_child(false);
    m_paned.set_shrink_start_child(false);
    set_child(m_paned);

    on_preset_changed();
}

void Shell::build_sidebar() {
    auto* heading = Gtk::make_managed<Gtk::Label>("Body");
    heading->add_css_class("heading");
    heading->set_halign(Gtk::Align::START);
    m_sidebar.set_margin(12);
    m_sidebar.append(*heading);

    std::vector<Glib::ustring> names;
    for (Preset p : kPresets) names.emplace_back(std::string(preset_name(p)));
    m_preset.set_model(Gtk::StringList::create(names));
    m_preset.set_tooltip_text("Body preset");
    m_preset.property_selected().signal_changed().connect(sigc::mem_fun(*this, &Shell::on_preset_changed));
    m_reset.set_icon_name("edit-undo-symbolic");
    m_reset.set_tooltip_text("Back to the preset");
    m_reset.signal_clicked().connect(sigc::mem_fun(*this, &Shell::on_preset_changed));
    auto* row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 6);
    m_preset.set_hexpand(true);
    row->append(m_preset);
    row->append(m_reset);
    m_sidebar.append(*row);

    auto* grid = Gtk::make_managed<Gtk::Grid>();
    grid->set_row_spacing(2);
    int r = 0;
    for (const SliderSpec& spec : kSliderSpecs) {
        auto adj = Gtk::Adjustment::create(spec.min, spec.min, spec.max, spec.step, spec.step * 10, 0);
        auto* label = Gtk::make_managed<Gtk::Label>(spec.label);
        label->set_halign(Gtk::Align::START);
        label->add_css_class("caption");
        auto* scale = Gtk::make_managed<Gtk::Scale>(adj, Gtk::Orientation::HORIZONTAL);
        scale->set_digits(spec.digits);
        scale->set_draw_value(true);
        scale->set_value_pos(Gtk::PositionType::RIGHT);
        scale->set_hexpand(true);
        adj->signal_value_changed().connect(sigc::mem_fun(*this, &Shell::on_slider_changed));
        grid->attach(*label, 0, r++);
        grid->attach(*scale, 0, r++);
        m_sliders.push_back({spec.field, adj});
    }
    m_sidebar.append(*grid);

    m_facts.set_halign(Gtk::Align::START);
    m_facts.set_xalign(0);
    m_facts.add_css_class("dim-label");
    m_sidebar.append(m_facts);
}

void Shell::on_preset_changed() {
    const auto i = std::min<unsigned>(m_preset.get_selected(), std::size(kPresets) - 1);
    m_body = preset(kPresets[i]);
    m_updating = true;
    for (Slider& s : m_sliders) s.adjustment->set_value(m_body.*(s.field));
    m_updating = false;
    apply_body(true);
}

void Shell::on_slider_changed() {
    if (m_updating) return;
    for (const Slider& s : m_sliders) m_body.*(s.field) = s.adjustment->get_value();
    apply_body(false);
}

void Shell::apply_body(bool reframe) {
    m_viewport.set_body(m_body);
    if (reframe) m_viewport.frame_figure();

    // Proportion readout, in the units an artist checks.
    const Skeleton s = build_rest_skeleton(m_body);
    const Landmarks& L = s.landmarks;
    const double H = L.crown - L.chin;
    m_facts.set_text(std::format("{:.0f} cm, {:.2f} heads tall\n"
                                 "Legs {:.2f} of the height\n"
                                 "Shoulders {:.2f} heads wide",
                                 m_body.stature_cm, m_body.heads, L.hip / L.crown, L.shoulder_width / H));
}

}  // namespace mannequin

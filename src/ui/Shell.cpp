#include "ui/Shell.hpp"
#include "core/Skeleton.hpp"

#include <giomm/menu.h>
#include <giomm/simpleaction.h>
#include <gtkmm/grid.h>
#include <gtkmm/scale.h>
#include <gtkmm/separator.h>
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
    const char* key;
    double BodyParams::*field;
    double min, max, step;
    int digits;
};
constexpr SliderSpec kSliderSpecs[] = {
    {"Height (cm)",     "stature",   &BodyParams::stature_cm, 70, 220, 1, 0},
    {"Heads tall",      "heads",     &BodyParams::heads,      3.5, 10, 0.05, 2},
    {"Age",             "age",       &BodyParams::age,        1, 90, 1, 0},
    {"Build",           "build",     &BodyParams::build,      0, 1, 0.01, 2},
    {"Mass",            "mass",      &BodyParams::mass,       0, 1, 0.01, 2},
    {"Leg length",      "legs",      &BodyParams::legs,       0.85, 1.15, 0.01, 2},
    {"Arm length",      "arms",      &BodyParams::arms,       0.9, 1.1, 0.01, 2},
    {"Neck length",     "neck",      &BodyParams::neck,       0.6, 1.5, 0.01, 2},
    {"Shoulder width",  "shoulders", &BodyParams::shoulders,  0.8, 1.3, 0.01, 2},
    {"Hip width",       "hips",      &BodyParams::hips,       0.8, 1.25, 0.01, 2},
};

int lens_index(double mm) {
    int best = 0;
    for (int i = 0; i < int(std::size(kLenses)); ++i)
        if (std::fabs(kLenses[i] - mm) < std::fabs(kLenses[best] - mm)) best = i;
    return best;
}

Gtk::Label& heading(const char* text) {
    auto* l = Gtk::make_managed<Gtk::Label>(text);
    l->add_css_class("heading");
    l->set_halign(Gtk::Align::START);
    return *l;
}

Gtk::Button& button(const char* label, const char* action, const char* tooltip) {
    auto* b = Gtk::make_managed<Gtk::Button>(label);
    b->set_action_name(action);
    b->set_tooltip_text(tooltip);
    b->set_hexpand(true);
    return *b;
}

std::string angles_text(const Quat& q) {
    const Vec3 a = to_angles(q);
    auto r = [](double v) { return std::fabs(v) < 0.5 ? 0.0 : v; };  // no "-0"
    return std::format("{:4.0f} {:4.0f} {:4.0f}", r(a.x), r(a.y), r(a.z));
}

}  // namespace

Shell::Shell() {
    set_title("Mannequin");
    set_default_size(1280, 820);
    setup_actions();

    // Header bar: undo/redo, lens, frame | main menu.
    m_undo.set_icon_name("edit-undo-symbolic");
    m_undo.set_action_name("win.undo");
    m_undo.set_tooltip_text("Undo (Ctrl+Z)");
    m_redo.set_icon_name("edit-redo-symbolic");
    m_redo.set_action_name("win.redo");
    m_redo.set_tooltip_text("Redo (Ctrl+Shift+Z)");
    auto* undo_box = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 0);
    undo_box->add_css_class("linked");
    undo_box->append(m_undo);
    undo_box->append(m_redo);
    m_header.pack_start(*undo_box);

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

    auto menu = Gio::Menu::create();
    menu->append("About Mannequin", "app.about");
    menu->append("Quit", "app.quit");
    m_menu.set_icon_name("open-menu-symbolic");
    m_menu.set_menu_model(menu);
    m_menu.set_tooltip_text("Main menu");
    m_header.pack_end(m_menu);
    set_titlebar(m_header);

    // Sidebar: Body / Pose pages.
    m_stack.add(build_pose_page(), "pose", "Pose");
    m_stack.add(build_body_page(), "body", "Body");
    m_switcher.set_stack(m_stack);
    m_switcher.set_halign(Gtk::Align::CENTER);
    m_switcher.set_margin(8);
    m_side.append(m_switcher);
    m_stack.set_vexpand(true);
    m_side.append(m_stack);
    m_side.set_size_request(300, -1);

    m_viewport.set_hexpand(true);
    m_viewport.set_vexpand(true);
    m_paned.set_start_child(m_side);
    m_paned.set_end_child(m_viewport);
    m_paned.set_resize_start_child(false);
    m_paned.set_shrink_start_child(false);
    set_child(m_paned);

    m_viewport.signal_edited().connect([this](bool done) {
        if (done) {
            m_history.commit(m_viewport.figure());
            update_undo_buttons();
        }
        sync_pose_controls();
    });
    m_viewport.signal_selection_changed().connect(sigc::mem_fun(*this, &Shell::on_selection_changed));
    m_viewport.signal_preset().connect(sigc::mem_fun(*this, &Shell::apply_pose_preset));

    // Open straight into a standing figure (SPEC principle 0).
    Figure f = m_viewport.figure();
    f.pose = pose_preset(m_viewport.skeleton(), m_viewport.mesh(), PosePreset::Standing);
    m_history = History<Figure>(f);
    m_viewport.set_figure(f);
    sync_from_figure();
    on_selection_changed(-1);
}

void Shell::setup_actions() {
    add_action("undo", sigc::mem_fun(*this, &Shell::undo));
    add_action("redo", sigc::mem_fun(*this, &Shell::redo));
    add_action("mirror", [this] {
        Figure f = m_history.current();
        f.pose = mirrored(m_viewport.skeleton(), f.pose);
        apply(f);
    });
    add_action("copy-left", [this] {
        Figure f = m_history.current();
        copy_side(m_viewport.skeleton(), f.pose, Side::Left);
        apply(f);
    });
    add_action("copy-right", [this] {
        Figure f = m_history.current();
        copy_side(m_viewport.skeleton(), f.pose, Side::Right);
        apply(f);
    });
    add_action("reset-joint", [this] {
        if (m_viewport.selected() < 0) return;
        Figure f = m_history.current();
        const J j[] = {static_cast<J>(m_viewport.selected())};
        reset_joints(f.pose, j);
        apply(f);
    });
    add_action("reset-limb", [this] {
        if (m_viewport.selected() < 0) return;
        Figure f = m_history.current();
        reset_joints(f.pose, limb_of(static_cast<J>(m_viewport.selected())));
        apply(f);
    });
    add_action("reset-pose", [this] {
        Figure f = m_history.current();
        reset_all(f.pose);
        apply(f);
    });
}

// ── Pages ───────────────────────────────────────────────────────────────────

Gtk::Widget& Shell::build_body_page() {
    auto* box = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::VERTICAL, 12);
    box->set_margin(12);

    std::vector<Glib::ustring> names;
    for (Preset p : kPresets) names.emplace_back(std::string(preset_name(p)));
    m_preset.set_model(Gtk::StringList::create(names));
    m_preset.set_tooltip_text("Body preset");
    m_preset.set_hexpand(true);
    m_preset.property_selected().signal_changed().connect(sigc::mem_fun(*this, &Shell::on_body_preset_changed));
    auto* reset = Gtk::make_managed<Gtk::Button>();
    reset->set_icon_name("view-refresh-symbolic");
    reset->set_tooltip_text("Back to the preset");
    reset->signal_clicked().connect(sigc::mem_fun(*this, &Shell::on_body_preset_changed));
    auto* row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 6);
    row->append(m_preset);
    row->append(*reset);
    box->append(*row);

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
        adj->signal_value_changed().connect([this, field = spec.field] { on_slider_changed(field); });
        grid->attach(*label, 0, r++);
        grid->attach(*scale, 0, r++);
        m_sliders.push_back({spec.field, adj});
    }
    box->append(*grid);

    m_facts.set_halign(Gtk::Align::START);
    m_facts.set_xalign(0);
    m_facts.add_css_class("dim-label");
    box->append(m_facts);

    auto* scroll = Gtk::make_managed<Gtk::ScrolledWindow>();
    scroll->set_policy(Gtk::PolicyType::NEVER, Gtk::PolicyType::AUTOMATIC);
    scroll->set_child(*box);
    return *scroll;
}

Gtk::Widget& Shell::build_pose_page() {
    auto* box = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::VERTICAL, 12);
    box->set_margin(12);

    // Presets: one click, or keys 1 .. 9 in the view.
    box->append(heading("Presets"));
    auto* presets = Gtk::make_managed<Gtk::Grid>();
    presets->set_row_spacing(4);
    presets->set_column_spacing(4);
    presets->set_column_homogeneous(true);
    for (int i = 0; i < int(std::size(kPosePresets)); ++i) {
        auto* b = Gtk::make_managed<Gtk::Button>(std::string(pose_preset_name(kPosePresets[i])));
        b->set_tooltip_text(std::format("Key {}", i + 1));
        b->signal_clicked().connect([this, i] { apply_pose_preset(i); });
        presets->attach(*b, i % 3, i / 3);
    }
    box->append(*presets);

    // The selected joint.
    box->append(*Gtk::make_managed<Gtk::Separator>());
    m_joint_name.add_css_class("heading");
    m_joint_name.set_halign(Gtk::Align::START);
    box->append(m_joint_name);
    auto* angles = Gtk::make_managed<Gtk::Grid>();
    angles->set_column_spacing(8);
    angles->set_row_spacing(4);
    const char* names[3] = {"Bend (x)", "Twist (y)", "Side (z)"};
    for (int a = 0; a < 3; ++a) {
        m_angle_label[a].set_text(names[a]);
        m_angle_label[a].set_halign(Gtk::Align::START);
        m_angle_label[a].add_css_class("caption");
        m_angle[a].set_adjustment(Gtk::Adjustment::create(0, -180, 180, 1, 10, 0));
        m_angle[a].set_digits(0);
        m_angle[a].set_numeric(true);
        m_angle[a].set_hexpand(true);
        m_angle[a].signal_value_changed().connect(sigc::mem_fun(*this, &Shell::on_angle_changed));
        angles->attach(m_angle_label[a], 0, a);
        angles->attach(m_angle[a], 1, a);
    }
    box->append(*angles);

    auto* resets = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 4);
    resets->add_css_class("linked");
    resets->append(button("Joint", "win.reset-joint", "Reset the selected joint"));
    resets->append(button("Limb", "win.reset-limb", "Reset the selected limb"));
    resets->append(button("All", "win.reset-pose", "Reset the whole pose"));
    auto* reset_row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
    auto* reset_label = Gtk::make_managed<Gtk::Label>("Reset");
    reset_label->add_css_class("caption");
    reset_row->append(*reset_label);
    resets->set_hexpand(true);
    reset_row->append(*resets);
    box->append(*reset_row);

    auto* sides = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 4);
    sides->add_css_class("linked");
    sides->append(button("Mirror", "win.mirror", "Mirror the pose left to right (Ctrl+M)"));
    sides->append(button("L → R", "win.copy-left", "Copy the left side onto the right"));
    sides->append(button("R → L", "win.copy-right", "Copy the right side onto the left"));
    box->append(*sides);

    // Joint list with angles.
    box->append(*Gtk::make_managed<Gtk::Separator>());
    box->append(heading("Joints"));
    const Skeleton& s = m_viewport.skeleton();
    for (int i = 0; i < kJointCount; ++i) {
        auto* row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
        row->set_margin_start(6);
        row->set_margin_end(6);
        auto* name = Gtk::make_managed<Gtk::Label>(std::string(s.joints[i].name));
        name->set_halign(Gtk::Align::START);
        name->set_hexpand(true);
        auto* vals = Gtk::make_managed<Gtk::Label>();
        vals->add_css_class("monospace");
        vals->add_css_class("dim-label");
        row->append(*name);
        row->append(*vals);
        m_joint_list.append(*row);
        m_joint_rows.push_back(vals);
    }
    m_joint_list.add_css_class("boxed-list");
    m_joint_list.set_selection_mode(Gtk::SelectionMode::SINGLE);
    m_joint_list.signal_row_selected().connect([this](Gtk::ListBoxRow* row) {
        if (m_updating) return;
        const int j = row ? row->get_index() : -1;
        m_viewport.set_selected(j);
        on_selection_changed(j);
    });
    box->append(m_joint_list);

    auto* scroll = Gtk::make_managed<Gtk::ScrolledWindow>();
    scroll->set_policy(Gtk::PolicyType::NEVER, Gtk::PolicyType::AUTOMATIC);
    scroll->set_child(*box);
    return *scroll;
}

// ── State ───────────────────────────────────────────────────────────────────

void Shell::apply(const Figure& f, const std::string& merge_key) {
    m_history.commit(f, merge_key);
    m_viewport.set_figure(f);
    sync_from_figure();
}

void Shell::undo() {
    if (!m_history.undo()) return;
    m_viewport.set_figure(m_history.current());
    sync_from_figure();
}

void Shell::redo() {
    if (!m_history.redo()) return;
    m_viewport.set_figure(m_history.current());
    sync_from_figure();
}

void Shell::update_undo_buttons() {
    if (auto a = std::dynamic_pointer_cast<Gio::SimpleAction>(lookup_action("undo"))) a->set_enabled(m_history.can_undo());
    if (auto a = std::dynamic_pointer_cast<Gio::SimpleAction>(lookup_action("redo"))) a->set_enabled(m_history.can_redo());
}

void Shell::sync_from_figure() {
    sync_body_controls();
    sync_pose_controls();
    update_undo_buttons();
}

void Shell::sync_body_controls() {
    const BodyParams& b = m_viewport.figure().body;
    m_updating = true;
    for (Slider& s : m_sliders) s.adjustment->set_value(b.*(s.field));
    m_updating = false;

    // Proportion readout, in the units an artist checks.
    const Landmarks& L = m_viewport.skeleton().landmarks;
    const double H = L.crown - L.chin;
    m_facts.set_text(std::format("{:.0f} cm, {:.2f} heads tall\n"
                                 "Legs {:.2f} of the height\n"
                                 "Shoulders {:.2f} heads wide",
                                 b.stature_cm, b.heads, L.hip / L.crown, L.shoulder_width / H));
}

void Shell::sync_pose_controls() {
    const Pose& p = m_viewport.figure().pose;
    for (int i = 0; i < kJointCount; ++i) m_joint_rows[i]->set_text(angles_text(p.rotation[i]));
    const int j = m_viewport.selected();
    if (j < 0) return;
    const Vec3 a = to_angles(p.rotation[j]);
    m_updating = true;
    m_angle[0].set_value(a.x);
    m_angle[1].set_value(a.y);
    m_angle[2].set_value(a.z);
    m_updating = false;
}

void Shell::on_selection_changed(int j) {
    const Skeleton& s = m_viewport.skeleton();
    m_updating = true;
    if (j < 0) {
        m_joint_name.set_text("No joint selected");
        m_joint_list.unselect_all();
    } else {
        m_joint_name.set_text(std::format("Joint: {}", s.joints[j].name));
        if (auto* row = m_joint_list.get_row_at_index(j)) m_joint_list.select_row(*row);
        const Limits& lim = s.joints[j].limits;
        const bool root = s.joints[j].parent < 0;
        const double mins[3] = {lim.min.x, lim.min.y, lim.min.z}, maxs[3] = {lim.max.x, lim.max.y, lim.max.z};
        for (int a = 0; a < 3; ++a) {
            const double lo = root ? -180 : mins[a], hi = root ? 180 : maxs[a];
            m_angle[a].set_range(lo, hi);
            m_angle[a].set_sensitive(lo != hi);
            m_angle_label[a].set_sensitive(lo != hi);
        }
    }
    for (int a = 0; a < 3; ++a) m_angle[a].set_visible(j >= 0);
    for (int a = 0; a < 3; ++a) m_angle_label[a].set_visible(j >= 0);
    m_updating = false;
    m_history.seal();
    sync_pose_controls();
}

// ── Handlers ────────────────────────────────────────────────────────────────

void Shell::on_body_preset_changed() {
    if (m_updating) return;
    const auto i = std::min<unsigned>(m_preset.get_selected(), std::size(kPresets) - 1);
    Figure f = m_history.current();
    f.body = preset(kPresets[i]);
    apply(f);
    m_viewport.frame_figure();
}

void Shell::on_slider_changed(double BodyParams::*field) {
    if (m_updating) return;
    Figure f = m_history.current();
    for (const Slider& s : m_sliders)
        if (s.field == field) f.body.*field = s.adjustment->get_value();
    std::string key = "body";
    for (const SliderSpec& spec : kSliderSpecs)
        if (spec.field == field) key += std::string(":") + spec.key;
    apply(f, key);
}

void Shell::on_angle_changed() {
    if (m_updating) return;
    const int j = m_viewport.selected();
    if (j < 0) return;
    const Skeleton& s = m_viewport.skeleton();
    Figure f = m_history.current();
    const Quat q = from_angles({m_angle[0].get_value(), m_angle[1].get_value(), m_angle[2].get_value()});
    f.pose.rotation[j] = s.joints[j].parent < 0 ? q : clamp_to_limits(s.joints[j], q);
    apply(f, std::format("angle:{}", j));
}

void Shell::apply_pose_preset(int index) {
    if (index < 0 || index >= int(std::size(kPosePresets))) return;
    Figure f = m_history.current();
    f.pose = pose_preset(m_viewport.skeleton(), m_viewport.mesh(), kPosePresets[index]);
    apply(f);
}

}  // namespace mannequin

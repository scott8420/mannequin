#include "ui/Shell.hpp"
#include "core/Skeleton.hpp"
#include "ui/Timing.hpp"

#include <giomm/menu.h>
#include <giomm/simpleaction.h>
#include <glibmm/main.h>
#include <gtkmm/grid.h>
#include <gtkmm/scale.h>
#include <gtkmm/separator.h>
#include <gtkmm/stringlist.h>
#include <gtkmm/picture.h>
#include <gtkmm/frame.h>
#include <gtkmm/colordialog.h>
#include <gtkmm/flowbox.h>
#include <gtkmm/eventcontrollerscroll.h>
#include <gtkmm/cssprovider.h>
#include <gtkmm/stylecontext.h>

#include <algorithm>
#include <cmath>
#include <format>

namespace mannequin {
namespace {

constexpr Preset kPresets[] = {Preset::AdultMale, Preset::AdultFemale, Preset::IdealMale, Preset::IdealFemale,
                               Preset::Child6,    Preset::Teen14,      Preset::HeroMale,  Preset::HeroFemale,
                               Preset::Elderly};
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
    auto file = Gio::Menu::create();
    file->append("New", "win.new");
    file->append("Open…", "win.open");
    file->append("Save", "win.save");
    file->append("Save As…", "win.save-as");
    menu->append_section(file);
    auto io = Gio::Menu::create();
    io->append("Export PNG…", "win.export-png");
    io->append("Import Pose…", "win.import-pose");
    io->append("Export Pose…", "win.export-pose");
    io->append("Import Figure…", "win.import-figure");
    io->append("Export Figure…", "win.export-figure");
    menu->append_section(io);
    auto app = Gio::Menu::create();
    app->append("About Mannequin", "app.about");
    app->append("Quit", "app.quit");
    menu->append_section(app);
    m_menu.set_icon_name("open-menu-symbolic");
    m_menu.set_menu_model(menu);
    m_menu.set_tooltip_text("Main menu");
    m_header.pack_end(m_menu);
    set_titlebar(m_header);

    // Sidebar: Body / Pose pages.
    startup_mark("shell: start");
    m_stack.add(build_pose_page(), "pose", "Pose");
    startup_mark("shell: pose page");
    m_stack.add(build_body_page(), "body", "Body");
    m_stack.add(build_camera_page(), "camera", "Camera");
    startup_mark("shell: body + camera pages");
    m_stack.add(build_light_page(), "light", "Light");
    startup_mark("shell: light page");
    // Light handles show in the view while the Light page is open.
    m_stack.property_visible_child_name().signal_changed().connect(
        [this] { m_viewport.set_show_lights(m_stack.get_visible_child_name() == "light"); });
    m_switcher.set_stack(m_stack);
    // Adwaita gives switcher buttons a 100 px minimum; four of them would
    // widen the sidebar.
    {
        auto css = Gtk::CssProvider::create();
        css->load_from_data(".page-switcher button { min-width: 0; padding-left: 6px; padding-right: 6px; }");
        Gtk::StyleContext::add_provider_for_display(Gdk::Display::get_default(), css,
                                                    GTK_STYLE_PROVIDER_PRIORITY_APPLICATION);
        m_switcher.add_css_class("page-switcher");
    }
    m_switcher.set_halign(Gtk::Align::FILL);
    m_switcher.set_margin(8);
    m_side.append(m_switcher);
    m_stack.set_vexpand(true);
    m_side.append(m_stack);
    m_side.set_size_request(300, -1);

    m_viewport.set_hexpand(true);
    m_viewport.set_vexpand(true);
    m_paned.set_start_child(m_side);
    // View column: the viewport with its readouts, the shot strip below.
    m_view_overlay.set_child(m_viewport);
    m_camera_info.add_css_class("osd");
    m_camera_info.add_css_class("caption");
    m_camera_info.set_halign(Gtk::Align::START);
    m_camera_info.set_valign(Gtk::Align::END);
    m_camera_info.set_margin(8);
    m_camera_info.set_can_target(false);
    m_view_overlay.add_overlay(m_camera_info);
    m_measure_info.add_css_class("osd");
    m_measure_info.set_halign(Gtk::Align::START);
    m_measure_info.set_valign(Gtk::Align::START);
    m_measure_info.set_margin(8);
    m_measure_info.set_can_target(false);
    m_measure_info.set_visible(false);
    m_view_overlay.add_overlay(m_measure_info);
    m_view_overlay.set_vexpand(true);
    m_view_column.append(m_view_overlay);
    m_view_column.append(build_shot_strip());
    m_paned.set_end_child(m_view_column);
    m_paned.set_resize_start_child(false);
    m_paned.set_shrink_start_child(false);
    set_child(m_paned);

    m_viewport.signal_edited().connect([this](bool done) {
        if (done) {
            m_history.commit(m_viewport.figure());
            update_undo_buttons();
            mark_dirty();
        }
        sync_pose_controls();
    });
    m_viewport.signal_selection_changed().connect(sigc::mem_fun(*this, &Shell::on_selection_changed));
    m_viewport.signal_preset().connect(sigc::mem_fun(*this, &Shell::apply_pose_preset));
    m_viewport.signal_shot_size().connect([this](int i) {
        m_shot_size.set_selected(i);   // fires apply_shot_preset if it changed
        apply_shot_preset();
    });
    m_viewport.signal_snapshot().connect(sigc::mem_fun(*this, &Shell::snapshot));
    m_viewport.signal_lights_edited().connect(sigc::mem_fun(*this, &Shell::sync_light_rows));
    m_viewport.signal_measuring().connect([this](bool on) {
        if (m_measure.get_active() != on) m_measure.set_active(on);
    });
    m_viewport.signal_measured().connect([this](const std::string& text) {
        m_measure_info.set_text(text);
        m_measure_info.set_visible(!text.empty());
    });
    m_viewport.signal_camera_info().connect([this](const std::string& text) { m_camera_info.set_text(text); });

    // Open straight into a standing figure (SPEC principle 0).
    Figure f = m_viewport.figure();
    f.pose = pose_preset(m_viewport.skeleton(), m_viewport.mesh(), PosePreset::Standing);
    m_history = History<Figure>(f);
    m_viewport.set_figure(f);
    sync_from_figure();
    on_selection_changed(-1);

    // Continuous autosave: reopen where the last session left off.
    restore_autosave();
    update_title();
}

void Shell::setup_actions() {
    add_action("new", sigc::mem_fun(*this, &Shell::new_scene));
    add_action("open", sigc::mem_fun(*this, &Shell::open_scene));
    add_action("save", [this] { save_scene(false); });
    add_action("save-as", [this] { save_scene(true); });
    add_action("export-png", sigc::mem_fun(*this, &Shell::export_png));
    add_action("import-pose", sigc::mem_fun(*this, &Shell::import_pose));
    add_action("export-pose", sigc::mem_fun(*this, &Shell::export_pose));
    add_action("import-figure", sigc::mem_fun(*this, &Shell::import_figure));
    add_action("export-figure", sigc::mem_fun(*this, &Shell::export_figure));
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

    // The body's look: the wooden mannequin or the sculpted action figure.
    m_body_style.set_model(Gtk::StringList::create({std::string(body_style_name(BodyStyle::Wooden)),
                                                    std::string(body_style_name(BodyStyle::Anatomical))}));
    m_body_style.set_tooltip_text("Wooden mannequin, or a sculpted action figure (Build sets male or female forms)");
    m_body_style.property_selected().signal_changed().connect([this] {
        if (m_updating) return;
        Figure f = m_history.current();
        f.body.style = m_body_style.get_selected() == 1 ? BodyStyle::Anatomical : BodyStyle::Wooden;
        apply(f);
    });
    box->append(m_body_style);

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

Gtk::Widget& Shell::build_camera_page() {
    auto* box = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::VERTICAL, 12);
    box->set_margin(12);

    // Shot: size, height, facing, Dutch. Any change frames the figure.
    box->append(heading("Shot"));
    auto strings = [](const auto& list, auto name) {
        std::vector<Glib::ustring> v;
        for (auto x : list) v.emplace_back(std::string(name(x)));
        return Gtk::StringList::create(v);
    };
    m_shot_size.set_model(strings(kShotSizes, shot_size_name));
    m_shot_size.set_selected(5);   // full
    m_shot_size.set_tooltip_text("Shot size (F1 to F7 in the view)");
    m_shot_height.set_model(strings(kShotHeights, shot_height_name));
    m_shot_height.set_tooltip_text("Camera height");
    m_shot_facing.set_model(strings(kShotFacings, shot_facing_name));
    m_shot_facing.set_tooltip_text("Which side of the figure");
    m_dutch.set_label("Dutch tilt");
    for (Gtk::DropDown* d : {&m_shot_size, &m_shot_height, &m_shot_facing})
        d->property_selected().signal_changed().connect(sigc::mem_fun(*this, &Shell::apply_shot_preset));
    m_dutch.signal_toggled().connect(sigc::mem_fun(*this, &Shell::apply_shot_preset));
    auto* shot = Gtk::make_managed<Gtk::Grid>();
    shot->set_row_spacing(4);
    shot->set_column_spacing(8);
    const char* labels[] = {"Size", "Height", "Side"};
    Gtk::DropDown* drops[] = {&m_shot_size, &m_shot_height, &m_shot_facing};
    for (int i = 0; i < 3; ++i) {
        auto* l = Gtk::make_managed<Gtk::Label>(labels[i]);
        l->set_halign(Gtk::Align::START);
        l->add_css_class("caption");
        drops[i]->set_hexpand(true);
        shot->attach(*l, 0, i);
        shot->attach(*drops[i], 1, i);
    }
    box->append(*shot);
    auto* again = Gtk::make_managed<Gtk::Button>("Frame shot");
    again->set_tooltip_text("Frame the figure again with these settings");
    again->signal_clicked().connect(sigc::mem_fun(*this, &Shell::apply_shot_preset));
    auto* shot_row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
    m_dutch.set_hexpand(true);
    shot_row->append(m_dutch);
    shot_row->append(*again);
    box->append(*shot_row);

    // Views: perspective and the orthographic drafting views.
    box->append(heading("View"));
    auto* views = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 0);
    views->add_css_class("linked");
    auto view_button = [&](const char* label, const char* tip, auto fn) {
        auto* b = Gtk::make_managed<Gtk::Button>(label);
        b->set_tooltip_text(tip);
        b->set_hexpand(true);
        b->signal_clicked().connect(fn);
        views->append(*b);
    };
    view_button("Persp", "Perspective (Ctrl+0)", [this] { m_viewport.view_perspective(); });
    view_button("Front", "Front, orthographic (Ctrl+1)", [this] { m_viewport.view_ortho(OrthoView::Front); });
    view_button("Side", "Side, orthographic (Ctrl+2)", [this] { m_viewport.view_ortho(OrthoView::Side); });
    view_button("Back", "Back, orthographic (Ctrl+3)", [this] { m_viewport.view_ortho(OrthoView::Back); });
    view_button("Top", "Top, orthographic (Ctrl+4)", [this] { m_viewport.view_ortho(OrthoView::Top); });
    box->append(*views);

    // Frame guide.
    box->append(heading("Frame"));
    std::vector<Glib::ustring> aspects;
    for (const FrameAspect& fa : kFrameAspects) aspects.emplace_back(std::string(fa.name));
    aspects.emplace_back("Custom");
    m_frame_aspect.set_model(Gtk::StringList::create(aspects));
    m_frame_aspect.set_hexpand(true);
    m_custom_ratio.set_adjustment(Gtk::Adjustment::create(2.0, 0.5, 4.0, 0.01, 0.1, 0));
    m_custom_ratio.set_digits(2);
    m_custom_ratio.set_tooltip_text("Custom width : height");
    m_custom_ratio.set_sensitive(false);
    m_frame_aspect.property_selected().signal_changed().connect(sigc::mem_fun(*this, &Shell::apply_overlays));
    m_custom_ratio.signal_value_changed().connect(sigc::mem_fun(*this, &Shell::apply_overlays));
    auto* frame_row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
    frame_row->append(m_frame_aspect);
    frame_row->append(m_custom_ratio);
    box->append(*frame_row);
    auto check = [&](Gtk::CheckButton& c, const char* label, bool on) {
        c.set_label(label);
        c.set_active(on);
        c.signal_toggled().connect(sigc::mem_fun(*this, &Shell::apply_overlays));
        return &c;
    };
    auto* guides = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
    guides->append(*check(m_thirds, "Thirds", false));
    guides->append(*check(m_action_safe, "Action safe", false));
    guides->append(*check(m_title_safe, "Title safe", false));
    box->append(*guides);

    // Drawing-transfer grid: square cells over the frame, to copy the drawing
    // onto another page by the grid method.
    {
        std::vector<Glib::ustring> sizes;
        for (int n : kGridSizes) sizes.emplace_back(n == 0 ? std::string("No transfer grid") : std::format("Grid, {} squares across", n));
        sizes.emplace_back("Custom grid");
        m_transfer.set_model(Gtk::StringList::create(sizes));
        m_transfer_custom.set_adjustment(Gtk::Adjustment::create(20, kGridMin, kGridMax, 1, 4, 0));
        m_transfer_custom.set_digits(0);
        m_transfer_custom.set_numeric(true);
        m_transfer_custom.set_tooltip_text("Squares across the frame");
        m_transfer_custom.set_sensitive(false);
        m_transfer_custom.signal_value_changed().connect(sigc::mem_fun(*this, &Shell::apply_overlays));
        m_transfer.set_hexpand(true);
        m_transfer.set_tooltip_text("A grid of square cells over the frame, for copying the drawing onto another page");
        m_transfer.property_selected().signal_changed().connect(sigc::mem_fun(*this, &Shell::apply_overlays));
        auto* row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
        row->append(m_transfer);
        row->append(m_transfer_custom);
        row->append(*check(m_transfer_diagonals, "Diagonals", false));
        box->append(*row);
    }

    // Drafting overlays and the measure tool.
    box->append(heading("Overlays"));
    auto* over = Gtk::make_managed<Gtk::Grid>();
    over->set_column_spacing(8);
    over->set_row_spacing(2);
    over->attach(*check(m_horizon, "Horizon", false), 0, 0);
    over->attach(*check(m_vanishing, "Vanishing points", false), 1, 0);
    over->attach(*check(m_grid, "Floor grid", true), 0, 1);
    over->attach(*check(m_ruler, "Head ruler", false), 1, 1);
    over->attach(*check(m_landmarks, "Landmarks", false), 0, 2);
    over->attach(*check(m_boxes, "Box mode", false), 1, 2);
    box->append(*over);
    m_measure.set_label("Measure (M)");
    m_measure.set_tooltip_text("Click two points on the figure or the floor");
    m_measure.signal_toggled().connect([this] { m_viewport.set_measuring(m_measure.get_active()); });
    box->append(m_measure);

    auto* scroll = Gtk::make_managed<Gtk::ScrolledWindow>();
    scroll->set_policy(Gtk::PolicyType::NEVER, Gtk::PolicyType::AUTOMATIC);
    scroll->set_child(*box);
    return *scroll;
}

Gtk::Widget& Shell::build_shot_strip() {
    m_strip.set_margin(6);
    auto* scroll = Gtk::make_managed<Gtk::ScrolledWindow>();
    scroll->set_policy(Gtk::PolicyType::AUTOMATIC, Gtk::PolicyType::NEVER);
    scroll->set_child(m_strip);
    scroll->set_size_request(-1, 128);
    scroll->add_css_class("view");
    rebuild_strip();
    return *scroll;
}

void Shell::rebuild_strip() {
    while (auto* child = m_strip.get_first_child()) m_strip.remove(*child);

    auto* snap = Gtk::make_managed<Gtk::Button>();
    snap->set_icon_name("camera-photo-symbolic");
    snap->set_tooltip_text("Snapshot: save this camera as a shot (S)");
    snap->set_valign(Gtk::Align::CENTER);
    snap->signal_clicked().connect(sigc::mem_fun(*this, &Shell::snapshot));
    m_strip.append(*snap);

    if (m_shots.empty()) {
        auto* hint = Gtk::make_managed<Gtk::Label>("Saved shots appear here. Press S in the view to snapshot the camera.");
        hint->add_css_class("dim-label");
        m_strip.append(*hint);
        return;
    }
    for (int i = 0; i < int(m_shots.size()); ++i) {
        auto* card = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::VERTICAL, 2);
        auto* recall = Gtk::make_managed<Gtk::Button>();
        recall->add_css_class("flat");
        recall->set_tooltip_text(std::format("Go to shot {}", m_shots[i].name));
        auto* pic = Gtk::make_managed<Gtk::Picture>();
        if (m_thumbs[i]) pic->set_paintable(m_thumbs[i]);
        pic->set_size_request(150, 84);
        pic->set_content_fit(Gtk::ContentFit::CONTAIN);
        recall->set_child(*pic);
        recall->signal_clicked().connect([this, i] {
            const Shot& sh = m_shots[i];
            select_aspect(sh.aspect);
            m_viewport.set_camera(camera_from_shot(sh));
        });
        auto* row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 2);
        auto* name = Gtk::make_managed<Gtk::Label>(m_shots[i].name);
        name->set_size_request(110, -1);
        name->set_xalign(0);
        name->set_margin_start(6);
        name->add_css_class("caption-heading");
        auto* del = Gtk::make_managed<Gtk::Button>();
        del->set_icon_name("window-close-symbolic");
        del->add_css_class("flat");
        del->set_tooltip_text("Delete this shot");
        del->signal_clicked().connect([this, i] {
            m_shots.erase(m_shots.begin() + i);
            m_thumbs.erase(m_thumbs.begin() + i);
            mark_dirty();
            Glib::signal_idle().connect_once([this] { rebuild_strip(); });
        });
        row->append(*name);
        row->append(*del);
        card->append(*recall);
        card->append(*row);
        m_strip.append(*card);
    }
}

void Shell::snapshot() {
    m_shots.push_back(shot_from_camera(m_viewport.camera(), shot_name(m_next_shot++), current_aspect_name()));
    m_thumbs.push_back(m_viewport.render_thumbnail(300));
    rebuild_strip();
    mark_dirty();
}

void Shell::apply_shot_preset() {
    if (m_updating) return;
    m_viewport.frame_shot(kShotSizes[std::min<unsigned>(m_shot_size.get_selected(), std::size(kShotSizes) - 1)],
                          kShotHeights[std::min<unsigned>(m_shot_height.get_selected(), std::size(kShotHeights) - 1)],
                          kShotFacings[std::min<unsigned>(m_shot_facing.get_selected(), std::size(kShotFacings) - 1)],
                          m_dutch.get_active());
}

void Shell::apply_overlays() {
    Overlays o;
    const unsigned i = m_frame_aspect.get_selected();
    const bool custom = i >= std::size(kFrameAspects);
    m_custom_ratio.set_sensitive(custom);
    o.frame_ratio = custom ? m_custom_ratio.get_value() : kFrameAspects[i].ratio;
    o.thirds = m_thirds.get_active();
    const unsigned g = m_transfer.get_selected();
    const bool custom_grid = g >= std::size(kGridSizes);
    m_transfer_custom.set_sensitive(custom_grid);
    o.transfer = custom_grid ? m_transfer_custom.get_value_as_int() : kGridSizes[g];
    o.transfer_diagonals = m_transfer_diagonals.get_active();
    m_transfer_diagonals.set_sensitive(o.transfer > 0);
    o.action_safe = m_action_safe.get_active();
    o.title_safe = m_title_safe.get_active();
    o.horizon = m_horizon.get_active();
    o.vanishing = m_vanishing.get_active();
    o.grid = m_grid.get_active();
    o.ruler = m_ruler.get_active();
    o.landmarks = m_landmarks.get_active();
    o.boxes = m_boxes.get_active();
    m_viewport.set_overlays(o);
}

// ── State ───────────────────────────────────────────────────────────────────

void Shell::apply(const Figure& f, const std::string& merge_key) {
    m_history.commit(f, merge_key);
    m_viewport.set_figure(f);
    sync_from_figure();
    mark_dirty();
}

void Shell::undo() {
    if (!m_history.undo()) return;
    m_viewport.set_figure(m_history.current());
    sync_from_figure();
    mark_dirty();
}

void Shell::redo() {
    if (!m_history.redo()) return;
    m_viewport.set_figure(m_history.current());
    sync_from_figure();
    mark_dirty();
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
    m_body_style.set_selected(b.style == BodyStyle::Anatomical ? 1 : 0);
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
    const BodyStyle style = f.body.style;   // a preset changes proportions, not the look
    f.body = preset(kPresets[i]);
    f.body.style = style;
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

// ── Light page ──────────────────────────────────────────────────────────────

namespace {
// Light colours are linear in the scene; the colour buttons show sRGB.
Gdk::RGBA to_rgba(const Vec3& linear) {
    auto e = [](double v) { return std::pow(std::clamp(v, 0.0, 1.0), 1 / 2.2); };
    Gdk::RGBA c;
    c.set_rgba(e(linear.x), e(linear.y), e(linear.z), 1);
    return c;
}
Vec3 from_rgba(const Gdk::RGBA& c) {
    return {std::pow(c.get_red(), 2.2), std::pow(c.get_green(), 2.2), std::pow(c.get_blue(), 2.2)};
}
// Scrolling the page over a slider scrolls the page; it never moves the slider.
void scroll_page_not_slider(Gtk::Widget& w, Gtk::ScrolledWindow* page) {
    auto sc = Gtk::EventControllerScroll::create();
    sc->set_flags(Gtk::EventControllerScroll::Flags::VERTICAL | Gtk::EventControllerScroll::Flags::HORIZONTAL);
    sc->set_propagation_phase(Gtk::PropagationPhase::CAPTURE);
    sc->signal_scroll().connect(
        [page, c = sc.get()](double, double dy) {
            if (page) {
                auto adj = page->get_vadjustment();
                const double step = c->get_unit() == Gdk::ScrollUnit::WHEEL ? 48 : 1;
                adj->set_value(std::clamp(adj->get_value() + dy * step, adj->get_lower(),
                                          adj->get_upper() - adj->get_page_size()));
            }
            return true;
        },
        false);
    w.add_controller(sc);
}
}  // namespace

Gtk::Widget& Shell::build_light_page() {
    auto* box = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::VERTICAL, 12);
    box->set_margin(12);

    box->append(heading("Presets"));
    auto* presets = Gtk::make_managed<Gtk::FlowBox>();
    presets->set_selection_mode(Gtk::SelectionMode::NONE);
    presets->set_max_children_per_line(2);
    presets->set_min_children_per_line(2);
    presets->set_homogeneous(true);
    presets->set_column_spacing(4);
    presets->set_row_spacing(4);
    for (LightPreset p : kLightPresets) {
        auto* b = Gtk::make_managed<Gtk::Button>(std::string(light_preset_name(p)));
        b->signal_clicked().connect([this, p] { apply_light_preset(p); });
        presets->append(*b);
    }
    box->append(*presets);

    // Ambient fill.
    auto* amb_row = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
    auto* amb_label = Gtk::make_managed<Gtk::Label>("Ambient");
    amb_label->add_css_class("caption");
    m_ambient = Gtk::Adjustment::create(m_viewport.ambient(), 0, 1, 0.01, 0.1, 0);
    auto* amb = Gtk::make_managed<Gtk::Scale>(m_ambient, Gtk::Orientation::HORIZONTAL);
    amb->set_hexpand(true);
    amb->set_draw_value(true);
    amb->set_digits(2);
    amb->set_value_pos(Gtk::PositionType::RIGHT);
    m_ambient->signal_value_changed().connect([this] { if (!m_light_sync) apply_lights(); });
    m_light_scroll = Gtk::make_managed<Gtk::ScrolledWindow>();
    scroll_page_not_slider(*amb, m_light_scroll);
    amb_row->append(*amb_label);
    amb_row->append(*amb);
    box->append(*amb_row);

    auto* lights_head = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 8);
    auto& lh = heading("Lights");
    lh.set_hexpand(true);
    lights_head->append(lh);
    m_add_light.set_icon_name("list-add-symbolic");
    m_add_light.set_tooltip_text("Add a light (up to four)");
    m_add_light.add_css_class("flat");
    m_add_light.signal_clicked().connect([this] {
        auto lights = m_viewport.lights();
        if (int(lights.size()) >= kMaxLights) return;
        Light l;
        l.position = light_position(m_viewport.light_target(), m_viewport.figure().placement.heading_deg,
                                    {-60.0 + 45.0 * double(lights.size()), 20, std::max(2.0, 1.7 * m_viewport.stature())});
        l.intensity = 0.4;
        l.softness = 0.8;
        l.casts_shadow = lights.empty();
        lights.push_back(l);
        m_viewport.set_lights(lights, m_viewport.ambient());
        rebuild_light_rows();
    });
    lights_head->append(m_add_light);
    box->append(*lights_head);
    auto* hint = Gtk::make_managed<Gtk::Label>("Drag a light's square in the view to move it round the figure.");
    hint->add_css_class("caption");
    hint->add_css_class("dim-label");
    hint->set_wrap(true);
    hint->set_xalign(0);
    hint->set_max_width_chars(30);
    box->append(*hint);
    box->append(m_light_rows);

    // Render style.
    box->append(heading("Style"));
    m_style.set_model(Gtk::StringList::create({"Shaded", "Ink outline", "Shaded + ink", "Cel", "Non-photo blue"}));
    m_style.set_selected(static_cast<unsigned>(m_viewport.look().style));
    m_style.property_selected().signal_changed().connect(sigc::mem_fun(*this, &Shell::apply_look));
    box->append(m_style);
    auto* look = Gtk::make_managed<Gtk::Grid>();
    look->set_row_spacing(4);
    look->set_column_spacing(8);
    m_line_weight.set_adjustment(Gtk::Adjustment::create(m_viewport.look().line_weight, 0.5, 6, 0.25, 1, 0));
    m_line_weight.set_digits(2);
    m_line_weight.set_hexpand(true);
    m_line_weight.signal_value_changed().connect(sigc::mem_fun(*this, &Shell::apply_look));
    m_line_color.set_dialog(Gtk::ColorDialog::create());
    {
        const Vec3 c = m_viewport.look().line_color;
        Gdk::RGBA rgba;
        rgba.set_rgba(c.x, c.y, c.z, 1);
        m_line_color.set_rgba(rgba);
    }
    m_line_color.property_rgba().signal_changed().connect(sigc::mem_fun(*this, &Shell::apply_look));
    m_tones.set_adjustment(Gtk::Adjustment::create(m_viewport.look().tones, 2, 4, 1, 1, 0));
    m_tones.set_hexpand(true);
    m_tones.signal_value_changed().connect(sigc::mem_fun(*this, &Shell::apply_look));
    const char* names[] = {"Line weight", "Line colour", "Tones"};
    Gtk::Widget* ws[] = {&m_line_weight, &m_line_color, &m_tones};
    for (int i = 0; i < 3; ++i) {
        auto* l = Gtk::make_managed<Gtk::Label>(names[i]);
        l->set_halign(Gtk::Align::START);
        l->add_css_class("caption");
        look->attach(*l, 0, i);
        look->attach(*ws[i], 1, i);
    }
    box->append(*look);
    apply_look();   // sets which controls are live

    rebuild_light_rows();
    auto* scroll = m_light_scroll;
    scroll->set_policy(Gtk::PolicyType::NEVER, Gtk::PolicyType::AUTOMATIC);
    scroll->set_child(*box);
    return *scroll;
}

void Shell::rebuild_light_rows() {
    while (Gtk::Widget* w = m_light_rows.get_first_child()) m_light_rows.remove(*w);
    m_light_widgets.clear();
    const auto& lights = m_viewport.lights();
    const Vec3 target = m_viewport.light_target();
    const double facing = m_viewport.figure().placement.heading_deg;
    m_light_sync = true;
    for (int i = 0; i < int(lights.size()); ++i) {
        const Light& l = lights[i];
        LightRow row;
        auto* frame = Gtk::make_managed<Gtk::Frame>();
        auto* g = Gtk::make_managed<Gtk::Grid>();
        g->set_margin(8);
        g->set_row_spacing(4);
        g->set_column_spacing(8);
        frame->set_child(*g);

        // Title row: on/off, name, colour, remove.
        auto* top = Gtk::make_managed<Gtk::Box>(Gtk::Orientation::HORIZONTAL, 6);
        row.on = Gtk::make_managed<Gtk::CheckButton>(l.casts_shadow ? "Key (casts the shadow)" : std::format("Light {}", i + 1));
        row.on->set_active(l.on);
        row.on->set_hexpand(true);
        row.on->signal_toggled().connect([this] { if (!m_light_sync) apply_lights(); });
        top->append(*row.on);
        row.color = Gtk::make_managed<Gtk::ColorDialogButton>(Gtk::ColorDialog::create());
        row.color->set_rgba(to_rgba(l.color));
        row.color->set_tooltip_text("Light colour");
        row.color->property_rgba().signal_changed().connect([this] { if (!m_light_sync) apply_lights(); });
        top->append(*row.color);
        if (i > 0) {
            auto* remove = Gtk::make_managed<Gtk::Button>();
            remove->set_icon_name("list-remove-symbolic");
            remove->add_css_class("flat");
            remove->set_tooltip_text("Remove this light");
            remove->signal_clicked().connect([this, i] {
                auto lights = m_viewport.lights();
                if (i < int(lights.size())) lights.erase(lights.begin() + i);
                m_viewport.set_lights(lights, m_viewport.ambient());
                Glib::signal_idle().connect_once([this] { rebuild_light_rows(); });
            });
            top->append(*remove);
        }
        g->attach(*top, 0, 0, 2, 1);

        const LightAngles a = light_angles(target, facing, l.position);
        row.intensity = Gtk::Adjustment::create(l.intensity, 0, 2, 0.01, 0.1, 0);
        row.softness = Gtk::Adjustment::create(l.softness, 0, 1, 0.01, 0.1, 0);
        row.azimuth = Gtk::Adjustment::create(a.azimuth_deg, -180, 180, 1, 15, 0);
        row.elevation = Gtk::Adjustment::create(a.elevation_deg, -80, 88, 1, 10, 0);
        const char* labels[] = {"Intensity", "Softness", "Around", "Height"};
        const char* tips[] = {"Brightness", "Hard (sharp shadow) to soft", "Degrees around the figure: 0 in front, 90 on its left",
                              "Degrees above the figure's middle"};
        Glib::RefPtr<Gtk::Adjustment> adjs[] = {row.intensity, row.softness, row.azimuth, row.elevation};
        for (int k = 0; k < 4; ++k) {
            auto* lab = Gtk::make_managed<Gtk::Label>(labels[k]);
            lab->set_halign(Gtk::Align::START);
            lab->add_css_class("caption");
            auto* sc = Gtk::make_managed<Gtk::Scale>(adjs[k], Gtk::Orientation::HORIZONTAL);
            sc->set_hexpand(true);
            sc->set_draw_value(true);
            sc->set_digits(k < 2 ? 2 : 0);
            sc->set_value_pos(Gtk::PositionType::RIGHT);
            sc->set_tooltip_text(tips[k]);
            adjs[k]->signal_value_changed().connect([this] { if (!m_light_sync) apply_lights(); });
            scroll_page_not_slider(*sc, m_light_scroll);
            g->attach(*lab, 0, k + 1);
            g->attach(*sc, 1, k + 1);
        }
        m_light_rows.append(*frame);
        m_light_widgets.push_back(row);
    }
    m_light_sync = false;
    m_add_light.set_sensitive(int(lights.size()) < kMaxLights);
}

void Shell::sync_light_rows() {
    mark_dirty();
    const auto& lights = m_viewport.lights();
    if (lights.size() != m_light_widgets.size()) return rebuild_light_rows();
    const Vec3 target = m_viewport.light_target();
    const double facing = m_viewport.figure().placement.heading_deg;
    m_light_sync = true;
    for (std::size_t i = 0; i < lights.size(); ++i) {
        const LightAngles a = light_angles(target, facing, lights[i].position);
        m_light_widgets[i].azimuth->set_value(a.azimuth_deg);
        m_light_widgets[i].elevation->set_value(a.elevation_deg);
    }
    m_light_sync = false;
}

void Shell::apply_lights() {
    auto lights = m_viewport.lights();
    const Vec3 target = m_viewport.light_target();
    const double facing = m_viewport.figure().placement.heading_deg;
    for (std::size_t i = 0; i < lights.size() && i < m_light_widgets.size(); ++i) {
        const LightRow& w = m_light_widgets[i];
        Light& l = lights[i];
        l.on = w.on->get_active();
        l.color = from_rgba(w.color->get_rgba());
        l.intensity = w.intensity->get_value();
        l.softness = w.softness->get_value();
        LightAngles a = light_angles(target, facing, l.position);
        a.azimuth_deg = w.azimuth->get_value();
        a.elevation_deg = w.elevation->get_value();
        l.position = light_position(target, facing, a);
        l.position.y = std::max(l.position.y, 0.05);
    }
    m_viewport.set_lights(lights, m_ambient ? m_ambient->get_value() : m_viewport.ambient());
    mark_dirty();
}

void Shell::apply_light_preset(LightPreset p) {
    const LightRig rig = light_preset(p, m_viewport.light_target(), m_viewport.figure().placement.heading_deg,
                                      m_viewport.stature());
    m_viewport.set_lights(rig.lights, rig.ambient);
    mark_dirty();
    m_light_sync = true;
    m_ambient->set_value(rig.ambient);
    m_light_sync = false;
    rebuild_light_rows();
}

void Shell::apply_look() {
    Viewport::Look look = m_viewport.look();
    look.style = static_cast<Style>(std::min<unsigned>(m_style.get_selected(), unsigned(Style::Blue)));
    look.line_weight = m_line_weight.get_value();
    const Gdk::RGBA c = m_line_color.get_rgba();
    look.line_color = {c.get_red(), c.get_green(), c.get_blue()};
    look.tones = m_tones.get_value_as_int();
    const bool lines = look.style != Style::Shaded;
    m_line_weight.set_sensitive(lines);
    m_line_color.set_sensitive(lines && look.style != Style::Blue);   // blue lines are always non-photo blue
    m_tones.set_sensitive(look.style == Style::Cel || look.style == Style::Blue);
    m_viewport.set_look(look);
    mark_dirty();
}

}  // namespace mannequin

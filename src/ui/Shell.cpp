#include "ui/Shell.hpp"
#include "core/Body.hpp"

#include <giomm/menu.h>
#include <gtkmm/stringlist.h>

#include <format>

namespace mannequin {
namespace {
constexpr Preset kPresets[] = {Preset::AdultMale, Preset::AdultFemale, Preset::Child6,
                               Preset::Teen14,    Preset::HeroMale,    Preset::HeroFemale, Preset::Elderly};
}

Shell::Shell() {
    set_title("Mannequin");
    set_default_size(1200, 800);

    auto menu = Gio::Menu::create();
    menu->append("About Mannequin", "app.about");
    menu->append("Quit", "app.quit");
    m_menu.set_icon_name("open-menu-symbolic");
    m_menu.set_menu_model(menu);
    m_menu.set_tooltip_text("Main menu");
    m_header.pack_end(m_menu);
    set_titlebar(m_header);

    std::vector<Glib::ustring> names;
    for (Preset p : kPresets) names.emplace_back(std::string(preset_name(p)));
    m_preset.set_model(Gtk::StringList::create(names));
    m_preset.property_selected().signal_changed().connect(sigc::mem_fun(*this, &Shell::on_preset_changed));

    auto* heading = Gtk::make_managed<Gtk::Label>("Body");
    heading->add_css_class("heading");
    heading->set_halign(Gtk::Align::START);
    m_facts.set_halign(Gtk::Align::START);
    m_facts.set_xalign(0);
    m_facts.add_css_class("dim-label");

    m_sidebar.set_margin(12);
    m_sidebar.set_size_request(240, -1);
    m_sidebar.append(*heading);
    m_sidebar.append(m_preset);
    m_sidebar.append(m_facts);

    m_viewport.set_hexpand(true);
    m_viewport.set_vexpand(true);
    m_paned.set_start_child(m_sidebar);
    m_paned.set_end_child(m_viewport);
    m_paned.set_resize_start_child(false);
    m_paned.set_shrink_start_child(false);
    set_child(m_paned);

    on_preset_changed();
}

void Shell::on_preset_changed() {
    const auto i = std::min<unsigned>(m_preset.get_selected(), std::size(kPresets) - 1);
    const BodyParams b = preset(kPresets[i]);
    m_viewport.set_body(b);
    m_facts.set_text(std::format("{:.0f} cm, {:.2g} heads tall\nage {:.0f}", b.stature_cm, b.heads, b.age));
}

}  // namespace mannequin

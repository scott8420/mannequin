#pragma once
#include <string_view>

// Body -- the numbers a figure is generated from. A figure is DATA, separate
// from its pose (SPEC principle 3): any pose applies to any BodyParams.
namespace mannequin {

// How the body is modelled: the classic wooden artist's mannequin, or a
// sculpted action figure (muscles, male or female forms by `build`, finger
// blocks). Same skeleton and joints either way.
enum class BodyStyle { Wooden, Anatomical };
std::string_view body_style_name(BodyStyle s);   // "Wooden mannequin", "Action figure"

struct BodyParams {
    double stature_cm = 176.0;  // floor to crown
    double heads      = 7.5;    // stature in head heights
    double age        = 30.0;   // years; drives leg proportion for children
    double build      = 1.0;    // 0 = feminine (narrow shoulders, wide hips) .. 1 = masculine
    double mass       = 0.4;    // 0 = slim .. 1 = heavy (girth; used by the mesh, not the rig)
    double legs       = 1.0;    // leg length multiplier, around the age default
    double arms       = 1.0;    // arm length multiplier
    double neck       = 1.0;    // neck length multiplier
    double shoulders  = 1.0;    // shoulder width multiplier (comic heroes: about 1.2)
    double hips       = 1.0;    // hip width multiplier
    BodyStyle style   = BodyStyle::Wooden;

    bool operator==(const BodyParams&) const = default;
};

// HeroMale / HeroFemale are the comic-book standard, not realism: 9 heads,
// a hero's shoulders 3 heads wide over narrow hips, long legs.
enum class Preset { AdultMale, AdultFemale, Child6, Teen14, HeroMale, HeroFemale, Elderly, IdealMale, IdealFemale };

BodyParams preset(Preset p);
std::string_view preset_name(Preset p);

// Age tables (piecewise linear between artists' standard points).
double heads_for_age(double age);       // about 4 at 1 year, 7.5 adult
double stature_for_age(double age);     // cm, average across sexes
double leg_factor_for_age(double age);  // relative leg length, 1.0 adult

// The action figure's widths keep to the head unit (Loomis gives them in
// heads), so an 8-head ideal is slimmer for its height than the 7.5-head
// figure as modelled; within reason, as a child is not a stout adult.
double figure_width_factor(const BodyParams& b);

}  // namespace mannequin

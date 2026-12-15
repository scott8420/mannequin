#include "core/Body.hpp"

#include <algorithm>
#include <array>
#include <utility>

namespace mannequin {
namespace {

// (age, value) points, interpolated linearly, clamped at both ends.
template <std::size_t N>
double table(const std::array<std::pair<double, double>, N>& t, double age) {
    if (age <= t.front().first) return t.front().second;
    if (age >= t.back().first) return t.back().second;
    for (std::size_t i = 1; i < N; ++i) {
        if (age <= t[i].first) {
            const auto [a0, v0] = t[i - 1];
            const auto [a1, v1] = t[i];
            return v0 + (v1 - v0) * (age - a0) / (a1 - a0);
        }
    }
    return t.back().second;
}

// The artists' standard: about 4 heads at one year, 7.5 from adulthood, a
// little less in old age as the spine settles.
constexpr std::array<std::pair<double, double>, 8> kHeads{{
    {1, 4.0}, {3, 4.75}, {6, 5.5}, {10, 6.25}, {14, 7.0}, {18, 7.5}, {60, 7.5}, {85, 7.25}}};

constexpr std::array<std::pair<double, double>, 8> kStature{{
    {1, 75}, {3, 95}, {6, 116}, {10, 138}, {14, 160}, {18, 170}, {60, 170}, {85, 164}}};

// Children's legs are relatively short; this scales hip height within the body.
constexpr std::array<std::pair<double, double>, 6> kLegs{{
    {1, 0.80}, {3, 0.88}, {6, 0.93}, {10, 0.97}, {14, 1.0}, {18, 1.0}}};

}  // namespace

double heads_for_age(double age) { return table(kHeads, age); }
double stature_for_age(double age) { return table(kStature, age); }
double leg_factor_for_age(double age) { return table(kLegs, age); }
double figure_width_factor(const BodyParams& b) { return std::clamp(7.5 / b.heads, 0.9, 1.05); }

BodyParams preset(Preset p) {
    BodyParams b;
    switch (p) {
    case Preset::AdultMale:   b.stature_cm = 176; b.heads = 7.5;  b.age = 30; b.build = 1.0; b.mass = 0.4; break;
    case Preset::AdultFemale: b.stature_cm = 163; b.heads = 7.5;  b.age = 30; b.build = 0.0; b.mass = 0.35; break;
    case Preset::Child6:      b.age = 6;  b.stature_cm = stature_for_age(6);  b.heads = heads_for_age(6);  b.build = 0.5; b.mass = 0.35; break;
    case Preset::Teen14:      b.age = 14; b.stature_cm = stature_for_age(14); b.heads = heads_for_age(14); b.build = 0.5; b.mass = 0.3; break;
    // Comic proportions: 9 heads, legs about half the height or more,
    // shoulders 3 heads wide on the man, about 2 on the woman with hips to match.
    case Preset::HeroMale:    b.stature_cm = 190; b.heads = 9.0; b.age = 30; b.build = 1.0; b.mass = 0.6;
                              b.legs = 1.05; b.shoulders = 1.47; b.hips = 0.92; break;
    case Preset::HeroFemale:  b.stature_cm = 178; b.heads = 9.0; b.age = 28; b.build = 0.0; b.mass = 0.4;
                              b.legs = 1.07; b.shoulders = 1.20; b.hips = 1.0; break;
    case Preset::Elderly:     b.age = 80; b.stature_cm = 166; b.heads = heads_for_age(80); b.build = 0.5; b.mass = 0.5; break;
    // The figure-drawing ideal (Loomis): 8 heads; chin 1, nipples 2, navel 3,
    // crotch 4, under the knees 6. The man about 2 1/3 heads across the
    // shoulders; the woman 2 across the shoulders, 1 at the waist, 1 1/2 at the hips.
    case Preset::IdealMale:   b.stature_cm = 183; b.heads = 8.0; b.age = 28; b.build = 1.0; b.mass = 0.4; b.legs = 1.04; break;
    case Preset::IdealFemale: b.stature_cm = 173; b.heads = 8.0; b.age = 26; b.build = 0.0; b.mass = 0.35; b.legs = 1.04; break;
    }
    return b;
}

std::string_view body_style_name(BodyStyle s) {
    return s == BodyStyle::Anatomical ? "Action figure" : "Wooden mannequin";
}

std::string_view preset_name(Preset p) {
    switch (p) {
    case Preset::AdultMale:   return "Adult male";
    case Preset::AdultFemale: return "Adult female";
    case Preset::Child6:      return "Child (6)";
    case Preset::Teen14:      return "Teen (14)";
    case Preset::HeroMale:    return "Comic hero (male)";
    case Preset::HeroFemale:  return "Comic hero (female)";
    case Preset::Elderly:     return "Elderly";
    case Preset::IdealMale:   return "Ideal male (8 heads)";
    case Preset::IdealFemale: return "Ideal female (8 heads)";
    }
    return {};
}

}  // namespace mannequin

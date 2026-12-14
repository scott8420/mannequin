// mannequin_selftest -- the core, checked with no display.
// Prints one line per failure and exits non-zero if anything failed.
#include "core/Body.hpp"
#include "core/Skeleton.hpp"

#include <cmath>
#include <cstdio>
#include <set>
#include <string>

using namespace mannequin;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...)                                                       \
    do {                                                                       \
        if (cond) ++g_pass;                                                    \
        else { ++g_fail; std::printf("FAIL %s:%d  ", __FILE__, __LINE__);      \
               std::printf(__VA_ARGS__); std::printf("\n"); }                  \
    } while (0)

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

static void check_structure(const Skeleton& s, const char* label) {
    std::set<std::string> names;
    for (int i = 0; i < kJointCount; ++i) {
        const Joint& j = s.joints[i];
        CHECK(!j.name.empty(), "%s: joint %d has no name", label, i);
        CHECK(names.insert(std::string(j.name)).second, "%s: duplicate name %s", label, j.name.data());
        CHECK(j.parent < i, "%s: %s parent %d not before it", label, j.name.data(), j.parent);
        CHECK(i == 0 ? j.parent == -1 : j.parent >= 0, "%s: %s root/parent wrong", label, j.name.data());
        if (i > 0) CHECK(length(j.offset) > 1e-4, "%s: %s has zero-length bone", label, j.name.data());
        // The rest pose must itself be legal.
        CHECK(j.limits.min.x <= 0 && 0 <= j.limits.max.x &&
              j.limits.min.y <= 0 && 0 <= j.limits.max.y &&
              j.limits.min.z <= 0 && 0 <= j.limits.max.z,
              "%s: rest pose outside limits at %s", label, j.name.data());
        if (j.hinge) {
            const int free = (j.limits.min.x != j.limits.max.x) + (j.limits.min.y != j.limits.max.y) +
                             (j.limits.min.z != j.limits.max.z);
            CHECK(free == 1, "%s: hinge %s has %d free axes", label, j.name.data(), free);
        }
    }
}

static void check_symmetry(const Skeleton& s, const char* label) {
    const J pairs[][2] = {{J::ClavicleL, J::ClavicleR}, {J::ShoulderL, J::ShoulderR}, {J::ElbowL, J::ElbowR},
                          {J::WristL, J::WristR}, {J::ThumbL, J::ThumbR}, {J::HipL, J::HipR},
                          {J::KneeL, J::KneeR}, {J::AnkleL, J::AnkleR}, {J::ToeL, J::ToeR}};
    for (auto [l, r] : pairs) {
        const Vec3 a = s.rest_world(l), b = s.rest_world(r);
        CHECK(a.x > 0 && near(a.x, -b.x, 1e-9) && near(a.y, b.y, 1e-9) && near(a.z, b.z, 1e-9),
              "%s: %s / %s not mirror images", label, s[l].name.data(), s[r].name.data());
    }
}

static void check_order(const Skeleton& s, const char* label) {
    const Landmarks& m = s.landmarks;
    CHECK(m.crown > m.chin && m.chin > s.rest_world(J::Neck).y && s.rest_world(J::Neck).y > m.shoulder &&
          m.shoulder > s.rest_world(J::Chest).y && s.rest_world(J::Chest).y > s.rest_world(J::Abdomen).y &&
          s.rest_world(J::Abdomen).y > m.hip && m.hip > m.knee && m.knee > m.ankle && m.ankle > 0,
          "%s: spine/leg landmarks out of order", label);
    CHECK(m.shoulder > m.elbow && m.elbow > m.wrist && m.wrist > m.fingertip && m.fingertip > 0,
          "%s: arm landmarks out of order", label);
    CHECK(s.rest_world(J::Head).y > m.chin && s.rest_world(J::Head).y < m.crown, "%s: head pivot not in the head", label);
}

int main() {
    // Every preset: structure, symmetry, order, stature and head height exact.
    for (Preset p : {Preset::AdultMale, Preset::AdultFemale, Preset::Child6, Preset::Teen14, Preset::HeroMale, Preset::HeroFemale,
                     Preset::Elderly}) {
        const BodyParams b = preset(p);
        const Skeleton s = build_rest_skeleton(b);
        const std::string label(preset_name(p));
        check_structure(s, label.c_str());
        check_symmetry(s, label.c_str());
        check_order(s, label.c_str());
        const double S = b.stature_cm / 100.0;
        CHECK(near(s.landmarks.crown, S, 1e-9), "%s: crown %.4f != stature %.4f", label.c_str(), s.landmarks.crown, S);
        CHECK(near(S - s.landmarks.chin, S / b.heads, 1e-9), "%s: head height wrong", label.c_str());
    }

    // Adult: the classic checks an artist would make on a 7.5-head figure.
    {
        const BodyParams b = preset(Preset::AdultMale);
        const Skeleton s = build_rest_skeleton(b);
        const double S = b.stature_cm / 100.0, H = S / b.heads;
        const Landmarks& m = s.landmarks;
        CHECK(m.fingertip > m.knee && m.fingertip < m.hip, "adult: fingertips not at mid-thigh (%.3f)", m.fingertip);
        CHECK(near(m.fingertip, 0.377 * S, 0.02 * S), "adult: fingertip %.3f far from 0.377 S", m.fingertip);
        CHECK(near(m.hip / S, 0.52, 0.02), "adult: hip at %.3f S, expected about half", m.hip / S);
        CHECK(near(m.shoulder_width / H, 2.0, 0.35), "adult male: shoulders %.2f heads wide", m.shoulder_width / H);
        CHECK(near(m.foot_length / H, 1.0, 0.25), "adult: foot %.2f heads long", m.foot_length / H);
        CHECK(near((m.elbow) / S, 0.63, 0.02), "adult: elbow at %.3f S (about the waist)", m.elbow / S);
    }

    // Comic heroes: 9 heads, the man's shoulders about 3 heads wide, legs
    // at least half the height, fingertips still at mid-thigh.
    for (Preset p : {Preset::HeroMale, Preset::HeroFemale}) {
        const BodyParams b = preset(p);
        const Skeleton s = build_rest_skeleton(b);
        const double S = b.stature_cm / 100.0, H = S / b.heads;
        const Landmarks& m = s.landmarks;
        const char* n = p == Preset::HeroMale ? "hero male" : "hero female";
        CHECK(near(b.heads, 9.0, 1e-9), "%s: not 9 heads", n);
        CHECK(m.hip / S >= 0.5, "%s: legs shorter than half (%.3f)", n, m.hip / S);
        CHECK(m.fingertip > m.knee && m.fingertip < m.hip, "%s: fingertips not at mid-thigh", n);
        if (p == Preset::HeroMale)
            CHECK(near(m.shoulder_width / H, 3.0, 0.2), "hero male: shoulders %.2f heads wide", m.shoulder_width / H);
        else
            CHECK(near(m.shoulder_width / H, 2.2, 0.3), "hero female: shoulders %.2f heads wide", m.shoulder_width / H);
    }

    // Build: feminine is narrower at the shoulders, wider at the hips.
    {
        BodyParams f = preset(Preset::AdultMale), mm = f;
        f.build = 0;
        const Skeleton sf = build_rest_skeleton(f), sm = build_rest_skeleton(mm);
        CHECK(sf.landmarks.shoulder_width < sm.landmarks.shoulder_width, "build: shoulders don't narrow");
        CHECK(sf.rest_world(J::HipL).x > sm.rest_world(J::HipL).x, "build: hips don't widen");
    }

    // Age tables: heads grow with age to adulthood, and so does relative leg length.
    for (double a = 1; a < 18; a += 0.5) {
        CHECK(heads_for_age(a + 0.5) >= heads_for_age(a), "heads_for_age not rising at %.1f", a);
        CHECK(leg_factor_for_age(a + 0.5) >= leg_factor_for_age(a), "leg factor not rising at %.1f", a);
    }
    CHECK(near(heads_for_age(1), 4.0, 1e-9) && near(heads_for_age(30), 7.5, 1e-9), "heads table endpoints");
    {
        const Skeleton c = build_rest_skeleton(preset(Preset::Child6));
        const Skeleton a = build_rest_skeleton(preset(Preset::AdultMale));
        CHECK(c.landmarks.hip / c.landmarks.crown < a.landmarks.hip / a.landmarks.crown,
              "child legs not relatively shorter than adult");
    }

    // Sliders at their extremes never break the chain.
    for (double legs : {0.5, 1.5})
        for (double heads : {3.0, 10.0}) {
            BodyParams b; b.legs = legs; b.heads = heads; b.neck = 2.0; b.arms = 1.5;
            const Skeleton s = build_rest_skeleton(b);
            char label[64];
            std::snprintf(label, sizeof label, "extreme legs=%.1f heads=%.0f", legs, heads);
            check_structure(s, label);
            check_order(s, label);
        }

    // Rotation sanity: a quarter turn about y takes +x to -z.
    {
        const Vec3 v = Quat::axis_angle({0, 1, 0}, deg2rad(90)).rotate({1, 0, 0});
        CHECK(near(v.x, 0, 1e-12) && near(v.y, 0, 1e-12) && near(v.z, -1, 1e-12), "quat rotate");
    }

    std::printf("selftest: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

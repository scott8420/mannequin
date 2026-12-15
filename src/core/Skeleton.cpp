#include "core/Skeleton.hpp"

#include "core/FigureData.hpp"

#include <algorithm>

namespace mannequin {
namespace {

// Adult landmark heights as fractions of stature (standard anthropometric
// segment ratios, which describe a body of about 7.5 heads).
constexpr double kAdultHeads   = 7.5;
constexpr double kChin0        = 1.0 - 1.0 / kAdultHeads;  // 0.8667
constexpr double kNeckBase     = 0.835;
constexpr double kShoulder     = 0.818;
constexpr double kClavicle     = 0.810;
constexpr double kChest        = 0.720;
constexpr double kAbdomen      = 0.610;
constexpr double kHip          = 0.520;
constexpr double kKnee         = 0.285;
constexpr double kAnkle        = 0.039;
constexpr double kUpperArm     = 0.188;  // shoulder -> elbow
constexpr double kForearm      = 0.145;  // elbow -> wrist
constexpr double kHand         = 0.108;  // wrist -> fingertip
constexpr double kFoot         = 0.152;
constexpr double kShoulderW    = 0.215;  // between the shoulder joints' centres (the deltoids add the rest)
constexpr double kHipJointW    = 0.100;  // between hip joint centres

Limits lim(Vec3 mn, Vec3 mx) { return {mn, mx}; }

}  // namespace

Vec3 Skeleton::rest_world(J j) const {
    Vec3 p{};
    for (int i = static_cast<int>(j); i >= 0; i = joints[i].parent) p = p + joints[i].offset;
    return p;
}

Skeleton build_rest_skeleton(const BodyParams& b) {
    const double S = b.stature_cm / 100.0;       // metres
    const double H = S / b.heads;                 // head height
    const double C = S - H;                       // chin height
    const double scale = C / kChin0;              // what "stature" the body below the chin acts like

    // Hip height: the adult ratio of the chin height, scaled for age and legs,
    // then kept inside sensible bounds so extreme sliders can't invert the body.
    const double legf = leg_factor_for_age(b.age) * b.legs;
    const double hipY = std::clamp(kHip / kChin0 * C * legf, 0.30 * C, 0.75 * C);

    // Torso landmarks are spread between hip and chin, leg landmarks between
    // floor and hip, so every slider keeps the chain in order.
    auto torso = [&](double f) { return hipY + (f - kHip) / (kChin0 - kHip) * (C - hipY); };
    auto leg   = [&](double f) { return f / kHip * hipY; };

    // The action figure's shoulder and hip joints sit where its body has them
    // (MakeHuman's joint centres, between its woman and man by build), so
    // the arms and legs turn about the right points of the sculpt.
    const bool figure = b.style == BodyStyle::Anatomical;
    const double t = std::clamp(b.build, 0.0, 1.0);
    auto data = [&](J j, int axis) {
        const auto& f = figure_data::kFemaleLandmarks.joint[static_cast<int>(j)];
        const auto& m = figure_data::kMaleLandmarks.joint[static_cast<int>(j)];
        return f[axis] + (m[axis] - f[axis]) * t;
    };

    const double shoulderY = torso(figure ? data(J::ShoulderL, 1) : kShoulder);
    const double neckBase = torso(kNeckBase);
    // The neck slider moves the neck base, but never down past the shoulders.
    const double neckY    = C - std::min((C - neckBase) * b.neck, 0.9 * (C - shoulderY));
    const double headY    = C + 0.2 * H;                    // skull pivot, about ear level
    const double clavY     = torso(kClavicle);
    const double chestY    = torso(kChest);
    const double abdY      = torso(kAbdomen);
    const double kneeY     = leg(kKnee);
    const double ankleY    = leg(kAnkle);

    // build: 0 feminine .. 1 masculine.
    const double wide = figure ? figure_width_factor(b) : 1.0;
    const double shoulderHalf = (figure ? data(J::ShoulderL, 0) : 0.5 * kShoulderW * (0.90 + 0.12 * b.build)) * scale * wide * b.shoulders;
    const double hipHalf      = (figure ? data(J::HipL, 0) : 0.5 * kHipJointW * (1.12 - 0.14 * b.build)) * scale * wide * b.hips;
    const double clavHalf     = 0.02 * scale;

    const double armS  = scale * b.arms;
    const double upper = kUpperArm * armS, fore = kForearm * armS, hand = kHand * armS;
    const double foot  = kFoot * scale * std::min(legf, 1.0);

    // World rest positions, then turned into parent-relative offsets below.
    std::array<Vec3, kJointCount> w{};
    auto at = [&](J j) -> Vec3& { return w[static_cast<int>(j)]; };

    at(J::Pelvis)  = {0, hipY, 0};
    at(J::Abdomen) = {0, abdY, 0};
    at(J::Chest)   = {0, chestY, 0};
    at(J::Neck)    = {0, neckY, 0};
    at(J::Head)    = {0, headY, 0};

    for (int side : {+1, -1}) {   // +1 = figure's left (+x)
        const bool L = side > 0;
        const double sx = side;
        at(L ? J::ClavicleL : J::ClavicleR) = {sx * clavHalf, clavY, 0.02 * scale};
        at(L ? J::ShoulderL : J::ShoulderR) = {sx * shoulderHalf, shoulderY, 0};
        at(L ? J::ElbowL : J::ElbowR)       = {sx * shoulderHalf, shoulderY - upper, 0};
        at(L ? J::WristL : J::WristR)       = {sx * shoulderHalf, shoulderY - upper - fore, 0};
        at(L ? J::ThumbL : J::ThumbR)       = {sx * (shoulderHalf - 0.008 * scale),
                                               shoulderY - upper - fore - 0.025 * scale, 0.02 * scale};
        at(L ? J::HipL : J::HipR)           = {sx * hipHalf, hipY - 0.03 * scale, 0};
        at(L ? J::KneeL : J::KneeR)         = {sx * hipHalf, kneeY, 0};
        at(L ? J::AnkleL : J::AnkleR)       = {sx * hipHalf, ankleY, 0};
        at(L ? J::ToeL : J::ToeR)           = {sx * hipHalf, 0.015 * scale, foot * 0.70};
    }

    // Limits, in degrees, for the left side and the spine (see Pose.hpp for
    // how the three numbers are read). Right-hand rule in the figure's frame:
    //   x  negative swings a hanging limb forward (+z); positive tips the
    //      spine, neck and head forward, and the foot and toes down.
    //   z  positive swings a left limb out to the side (+x).
    // Pinned down by selftest checks ("an elbow can't bend backwards").
    // The wrist hangs palm in, so flexion (toward the palm) is about z and
    // radial/ulnar deviation (thumb forward/back) is about x.
    const Limits spine  = lim({-30, -30, -25}, {45, 30, 25});
    const Limits neck   = lim({-40, -60, -35}, {50, 60, 35});
    const Limits head   = lim({-30, -20, -15}, {30, 20, 15});
    const Limits clav   = lim({-15, 0, -10}, {15, 0, 30});
    const Limits shldr  = lim({-180, -90, -40}, {60, 90, 180});
    const Limits elbow  = lim({-150, 0, 0}, {0, 0, 0});
    const Limits wrist  = lim({-20, -80, -80}, {30, 90, 70});
    const Limits thumb  = lim({-20, -30, -10}, {60, 30, 50});
    const Limits hip    = lim({-120, -45, -30}, {30, 45, 45});
    const Limits knee   = lim({0, 0, 0}, {150, 0, 0});
    const Limits ankle  = lim({-40, -15, -25}, {45, 15, 25});  // dorsiflexion 40: weight-bearing, as in a squat
    const Limits toe    = lim({-60, 0, 0}, {40, 0, 0});
    const Limits root   = lim({-180, -180, -180}, {180, 180, 180});

    auto mirror = [](Limits l) {   // the right side: y and z rotations flip sign
        return Limits{{l.min.x, -l.max.y, -l.max.z}, {l.max.x, -l.min.y, -l.min.z}};
    };

    Skeleton s;
    auto def = [&](J j, std::string_view name, J parent, Limits l, bool hinge = false) {
        const int i = static_cast<int>(j);
        const int p = parent == J::Count ? -1 : static_cast<int>(parent);
        s.joints[i] = {name, p, p < 0 ? w[i] : w[i] - w[p], l, hinge};
    };
    def(J::Pelvis,  "pelvis",  J::Count,   root);
    def(J::Abdomen, "abdomen", J::Pelvis,  spine);
    def(J::Chest,   "chest",   J::Abdomen, spine);
    def(J::Neck,    "neck",    J::Chest,   neck);
    def(J::Head,    "head",    J::Neck,    head);

    def(J::ClavicleL, "clavicle.L", J::Chest,     clav);
    def(J::ShoulderL, "shoulder.L", J::ClavicleL, shldr);
    def(J::ElbowL,    "elbow.L",    J::ShoulderL, elbow, true);
    def(J::WristL,    "wrist.L",    J::ElbowL,    wrist);
    def(J::ThumbL,    "thumb.L",    J::WristL,    thumb);
    def(J::ClavicleR, "clavicle.R", J::Chest,     mirror(clav));
    def(J::ShoulderR, "shoulder.R", J::ClavicleR, mirror(shldr));
    def(J::ElbowR,    "elbow.R",    J::ShoulderR, mirror(elbow), true);
    def(J::WristR,    "wrist.R",    J::ElbowR,    mirror(wrist));
    def(J::ThumbR,    "thumb.R",    J::WristR,    mirror(thumb));

    def(J::HipL,   "hip.L",   J::Pelvis, hip);
    def(J::KneeL,  "knee.L",  J::HipL,   knee, true);
    def(J::AnkleL, "ankle.L", J::KneeL,  ankle);
    def(J::ToeL,   "toe.L",   J::AnkleL, toe);
    def(J::HipR,   "hip.R",   J::Pelvis, mirror(hip));
    def(J::KneeR,  "knee.R",  J::HipR,   mirror(knee), true);
    def(J::AnkleR, "ankle.R", J::KneeR,  mirror(ankle));
    def(J::ToeR,   "toe.R",   J::AnkleR, mirror(toe));

    s.landmarks = {
        .crown = S, .chin = C, .shoulder = shoulderY,
        .elbow = shoulderY - upper, .wrist = shoulderY - upper - fore,
        .fingertip = shoulderY - upper - fore - hand,
        .hip = hipY, .knee = kneeY, .ankle = ankleY,
        .foot_length = foot, .shoulder_width = 2 * shoulderHalf,
    };
    return s;
}

}  // namespace mannequin

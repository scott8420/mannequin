// mannequin_selftest -- the core, checked with no display.
// Prints one line per failure and exits non-zero if anything failed.
#include "core/Body.hpp"
#include "core/Camera.hpp"
#include "core/Edit.hpp"
#include "core/Files.hpp"
#include "core/Mesh.hpp"
#include "core/IK.hpp"
#include "core/Pose.hpp"
#include "core/Scene.hpp"
#include "core/Skeleton.hpp"
#include "core/Storyboard.hpp"
#include "core/Lighting.hpp"
#include "core/Print.hpp"

#include <algorithm>
#include <filesystem>
#include <map>
#include <utility>

#include <cmath>
#include <cstdio>
#include <set>
#include <string>
#include <vector>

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

static bool near3(const Vec3& a, const Vec3& b, double tol) { return length(a - b) <= tol; }
static bool same_rot(const Quat& a, const Quat& b, double tol_rad) { return angle_between(a, b) <= tol_rad; }

// A deterministic spread of test values (no <random>, so runs are identical).
static double wave(int i, int k) { return std::sin(1.7 * i + 2.3 * k + 0.5 * i * k); }

// ── M1: pose, FK, limits ────────────────────────────────────────────────────
static void check_fk(const Skeleton& s, const char* label) {
    const Pose rest;
    const WorldPose w = forward_kinematics(s, rest);
    const auto skin = skinning_matrices(s, w);
    for (int i = 0; i < kJointCount; ++i) {
        CHECK(near3(w.position[i], s.rest_world(static_cast<J>(i)), 1e-12), "%s: rest FK moved %s", label, s.joints[i].name.data());
        const Vec3 probe = s.rest_world(static_cast<J>(i)) + Vec3{0.1, 0.2, 0.3};
        CHECK(near3(skin[i].transform_point(probe), probe, 1e-5), "%s: rest skin matrix of %s not identity", label, s.joints[i].name.data());
    }
    // The rest limbs are straight (two-bone IK relies on it).
    for (Limb l : {Limb::ArmL, Limb::ArmR, Limb::LegL, Limb::LegR}) {
        const LimbJoints lj = limb_joints(l);
        CHECK(length(cross(s[lj.mid].offset, s[lj.end].offset)) < 1e-12, "%s: rest limb %s not straight", label, s[lj.root].name.data());
    }

    // A posed figure: each skin matrix carries points along its bone.
    Pose p;
    p[J::ShoulderL] = from_angles({-70, 20, 30});
    p[J::ElbowL] = from_angles({-80, 0, 0});
    p[J::HipR] = from_angles({-40, 10, -10});
    p[J::KneeR] = from_angles({60, 0, 0});
    p[J::Chest] = from_angles({10, 15, -5});
    p.root_offset = {0.1, -0.05, 0.2};
    const WorldPose pw = forward_kinematics(s, p);
    const auto ps = skinning_matrices(s, pw);
    for (int i = 1; i < kJointCount; ++i) {
        const int par = s.joints[i].parent;
        const Vec3 mid_rest = (s.rest_world(static_cast<J>(i)) + s.rest_world(static_cast<J>(par))) * 0.5;
        const Vec3 mid_posed = (pw.position[i] + pw.position[par]) * 0.5;
        CHECK(near3(ps[par].transform_point(mid_rest), mid_posed, 1e-5), "%s: skin of %s misplaces its bone", label, s.joints[par].name.data());
        CHECK(near(length(pw.position[i] - pw.position[par]), length(s.joints[i].offset), 1e-12), "%s: bone to %s changed length", label, s.joints[i].name.data());
    }
    CHECK(near3(pw.pos(J::Pelvis), s.rest_world(J::Pelvis) + p.root_offset, 1e-12), "%s: root offset not applied", label);
}

static void check_angles_and_limits(const Skeleton& s) {
    // Angles round-trip exactly inside the limits.
    for (int i = 1; i < kJointCount; ++i) {
        const Joint& j = s.joints[i];
        for (int k = 0; k < 6; ++k) {
            const double tx = 0.5 + 0.5 * wave(i, k), ty = 0.5 + 0.5 * wave(i, k + 7), tz = 0.5 + 0.5 * wave(i, k + 13);
            Vec3 a{j.limits.min.x + tx * (j.limits.max.x - j.limits.min.x), j.limits.min.y + ty * (j.limits.max.y - j.limits.min.y),
                   j.limits.min.z + tz * (j.limits.max.z - j.limits.min.z)};
            const double sw = std::hypot(a.x, a.z);
            if (sw > 170) { a.x *= 170 / sw; a.z *= 170 / sw; }
            const Vec3 b = to_angles(from_angles(a));
            CHECK(near3(a, b, 1e-7), "angles round trip at %s (%.1f %.1f %.1f) -> (%.1f %.1f %.1f)", j.name.data(), a.x, a.y, a.z, b.x, b.y, b.z);
            CHECK(within_limits(j, from_angles(a), 1e-6), "in-range angles rejected at %s", j.name.data());
        }
        // Any rotation at all clamps to something legal, and legal rotations are left alone.
        for (int k = 0; k < 12; ++k) {
            const Quat q = Quat{wave(i, k), wave(i, k + 3), wave(i, k + 5), wave(i, k + 9)}.normalized();
            const Quat c = clamp_to_limits(j, q);
            CHECK(within_limits(j, c, 1e-6), "clamp left %s outside its limits", j.name.data());
            CHECK(same_rot(clamp_to_limits(j, c), c, 1e-9), "clamp not idempotent at %s", j.name.data());
        }
    }
    CHECK(near3(to_angles(Quat::axis_angle({1, 0, 0}, deg2rad(-90))), {-90, 0, 0}, 1e-9), "pure x bend reads as x");
    CHECK(near3(to_angles(Quat::axis_angle({0, 1, 0}, deg2rad(40))), {0, 40, 0}, 1e-9), "pure twist reads as y");
    CHECK(near3(to_angles(Quat::axis_angle({0, 0, 1}, deg2rad(150))), {0, 0, 150}, 1e-9), "big z swing reads as z");
}

// One joint bent by `deg` about one axis (after the limits), where does `probe` end up?
static WorldPose bent(const Skeleton& s, J j, Vec3 deg) {
    Pose p;
    p[j] = clamp_to_limits(s[j], from_angles(deg));
    return forward_kinematics(s, p);
}

static void check_signs(const Skeleton& s) {
    const WorldPose rest = forward_kinematics(s, Pose{});
    auto rp = [&](J j) { return rest.pos(j); };

    // Elbow: flexes forward, can't bend backwards.
    { const WorldPose w = bent(s, J::ElbowL, {-90, 0, 0});
      CHECK(w.pos(J::WristL).z > rp(J::ElbowL).z + 0.1, "elbow.L flexion doesn't bring the forearm forward"); }
    { const WorldPose w = bent(s, J::ElbowR, {-90, 0, 0});
      CHECK(w.pos(J::WristR).z > rp(J::ElbowR).z + 0.1, "elbow.R flexion doesn't bring the forearm forward"); }
    for (J e : {J::ElbowL, J::ElbowR}) {
        const Quat c = clamp_to_limits(s[e], from_angles({40, 0, 0}));
        CHECK(same_rot(c, Quat{}, 1e-9), "%s bends backwards", s[e].name.data());
        CHECK(same_rot(clamp_to_limits(s[e], from_angles({-60, 30, 20})), from_angles({-60, 0, 0}), 1e-9), "%s hinge lets other axes through", s[e].name.data());
    }
    // Knee: only bends back.
    for (J k : {J::KneeL, J::KneeR}) {
        const J a = k == J::KneeL ? J::AnkleL : J::AnkleR;
        CHECK(bent(s, k, {90, 0, 0}).pos(a).z < rp(k).z - 0.1, "%s doesn't bend back", s[k].name.data());
        CHECK(same_rot(clamp_to_limits(s[k], from_angles({-40, 0, 0})), Quat{}, 1e-9), "%s bends forward", s[k].name.data());
    }
    // Hip and shoulder flexion swing the limb forward; abduction swings it out.
    CHECK(bent(s, J::HipL, {-90, 0, 0}).pos(J::KneeL).z > 0.3, "hip.L flexion not forward");
    CHECK(bent(s, J::HipR, {-90, 0, 0}).pos(J::KneeR).z > 0.3, "hip.R flexion not forward");
    CHECK(bent(s, J::ShoulderL, {-90, 0, 0}).pos(J::ElbowL).z > 0.2, "shoulder.L flexion not forward");
    CHECK(bent(s, J::ShoulderL, {0, 0, 90}).pos(J::ElbowL).x > rp(J::ShoulderL).x + 0.2, "shoulder.L abduction not outward");
    CHECK(bent(s, J::ShoulderR, {0, 0, -90}).pos(J::ElbowR).x < rp(J::ShoulderR).x - 0.2, "shoulder.R abduction not outward");
    CHECK(bent(s, J::HipL, {0, 0, 40}).pos(J::KneeL).x > rp(J::HipL).x + 0.1, "hip.L abduction not outward");
    CHECK(bent(s, J::HipR, {0, 0, -40}).pos(J::KneeR).x < rp(J::HipR).x - 0.1, "hip.R abduction not outward");
    CHECK(bent(s, J::ShoulderL, {0, 0, 180}).pos(J::ElbowL).y > rp(J::ShoulderL).y + 0.2, "shoulder.L can't raise the arm overhead");
    // Hip flexion goes further than extension; adduction less than abduction.
    CHECK(bent(s, J::HipL, {60, 0, 0}).pos(J::KneeL).z > -0.25, "hip.L extends too far back");
    // Spine, neck and head: positive x tips forward.
    CHECK(bent(s, J::Abdomen, {30, 0, 0}).pos(J::Head).z > 0.1, "abdomen positive x doesn't lean forward");
    CHECK(bent(s, J::Neck, {40, 0, 0}).pos(J::Head).z > 0.02, "neck positive x doesn't nod forward");
    // Ankle: plantarflexion (toes down) 45, dorsiflexion (toes up) 40, enough for a squat with heels down.
    { const WorldPose w = bent(s, J::AnkleL, {40, 0, 0});
      CHECK(w.pos(J::ToeL).y < rp(J::ToeL).y - 0.02, "ankle positive x doesn't point the foot"); }
    CHECK(near(to_angles(clamp_to_limits(s[J::AnkleL], from_angles({-60, 0, 0}))).x, -40, 1e-9), "ankle dorsiflexion not limited to 40");
    CHECK(near(to_angles(clamp_to_limits(s[J::AnkleL], from_angles({80, 0, 0}))).x, 45, 1e-9), "ankle plantarflexion not limited to 45");
    // Toes: up (negative x) 60, down 40.
    CHECK(near(to_angles(clamp_to_limits(s[J::ToeL], from_angles({-90, 0, 0}))).x, -60, 1e-9), "toe extension not limited to 60");
    // Wrist (palm in): flexion is toward the palm, about z; up to 80.
    {
        const Vec3 tip_rest{rp(J::WristL).x, s.landmarks.fingertip, 0};
        Pose p; p[J::WristL] = clamp_to_limits(s[J::WristL], from_angles({0, 0, -70}));
        const WorldPose w = forward_kinematics(s, p);
        const Vec3 tip = skinning_matrices(s, w)[static_cast<int>(J::WristL)].transform_point(tip_rest);
        CHECK(tip.x < rp(J::WristL).x - 0.05, "wrist.L flexion doesn't turn the hand toward the palm");
        CHECK(near(to_angles(clamp_to_limits(s[J::WristL], from_angles({50, 0, 0}))).x, 30, 1e-9), "wrist deviation not limited");
    }
    // Clavicle: positive z shrugs the shoulder up.
    CHECK(bent(s, J::ClavicleL, {0, 0, 20}).pos(J::ShoulderL).y > rp(J::ShoulderL).y + 0.02, "clavicle.L shrug not up");
}

static void check_mirror(const Skeleton& s) {
    for (int i = 0; i < kJointCount; ++i) {
        const int m = mirror_joint(s, i);
        CHECK(mirror_joint(s, m) == i, "mirror_joint not an involution at %s", s.joints[i].name.data());
        const Vec3 a = s.rest_world(static_cast<J>(i)), b = s.rest_world(static_cast<J>(m));
        CHECK(near3(a, {-b.x, b.y, b.z}, 1e-9), "mirror_joint pairs %s with a non-mirror", s.joints[i].name.data());
    }
    Pose p;
    for (int i = 0; i < kJointCount; ++i)
        p.rotation[i] = clamp_to_limits(s.joints[i], Quat{1 + wave(i, 1), 0.6 * wave(i, 2), 0.6 * wave(i, 3), 0.6 * wave(i, 4)}.normalized());
    p.rotation[0] = from_angles({5, 20, -3});
    p.root_offset = {0.12, -0.1, 0.3};

    const Pose m = mirrored(s, p);
    const Pose mm = mirrored(s, m);
    bool same = near3(mm.root_offset, p.root_offset, 1e-12);
    for (int i = 0; i < kJointCount; ++i) same = same && same_rot(mm.rotation[i], p.rotation[i], 1e-12);
    CHECK(same, "mirroring twice isn't the identity");

    const WorldPose w = forward_kinematics(s, p), wm = forward_kinematics(s, m);
    for (int i = 0; i < kJointCount; ++i) {
        const Vec3 a = w.position[i], b = wm.position[mirror_joint(s, i)];
        CHECK(near3(a, {-b.x, b.y, b.z}, 1e-9), "mirrored pose: %s not reflected", s.joints[i].name.data());
    }
    // The mirrored pose of a legal pose is legal (limits are mirror images).
    for (int i = 1; i < kJointCount; ++i)
        CHECK(within_limits(s.joints[i], m.rotation[i], 1e-6), "mirrored %s breaks its limits", s.joints[i].name.data());

    for (Side side : {Side::Left, Side::Right}) {
        Pose c = p;
        c.rotation[0] = Quat{};            // a straight pelvis and spine, so the result is symmetric
        for (J j : {J::Abdomen, J::Chest, J::Neck, J::Head}) c[j] = Quat{};
        c.root_offset = {};
        copy_side(s, c, side);
        const WorldPose wc = forward_kinematics(s, c);
        for (int i = 0; i < kJointCount; ++i) {
            const Vec3 a = wc.position[i], b = wc.position[mirror_joint(s, i)];
            CHECK(near3(a, {-b.x, b.y, b.z}, 1e-9), "copy side: %s not symmetric", s.joints[i].name.data());
        }
        const J kept = side == Side::Left ? J::ElbowL : J::ElbowR;
        CHECK(same_rot(c[kept], p[kept], 1e-12), "copy side changed the source side");
    }
}

static void check_ik(const Skeleton& s, const char* label) {
    for (Limb l : {Limb::ArmL, Limb::ArmR, Limb::LegL, Limb::LegR}) {
        const LimbJoints lj = limb_joints(l);
        const bool arm = l == Limb::ArmL || l == Limb::ArmR;
        const double reach = length(s[lj.mid].offset) + length(s[lj.end].offset);
        const double sx = (l == Limb::ArmL || l == Limb::LegL) ? 1 : -1;

        // Reachable targets: forward, sideways, low, across.
        const std::vector<Vec3> dirs = arm ? std::vector<Vec3>{{0.2 * sx, -0.4, 0.8}, {0.8 * sx, -0.3, 0.3}, {0.1 * sx, -0.95, 0.2}, {0.3 * sx, 0.2, 0.9}}
                                           : std::vector<Vec3>{{0, -0.9, 0.4}, {0.3 * sx, -0.9, 0.1}, {0.05 * sx, -0.6, 0.7}, {0.0, -0.98, -0.15}};
        for (std::size_t k = 0; k < dirs.size(); ++k)
            for (double frac : {0.55, 0.8, 0.97}) {
                Pose p;
                const WorldPose w0 = forward_kinematics(s, p);
                const Vec3 a = w0.pos(lj.root);
                const Vec3 target = a + normalize(dirs[k]) * (frac * reach);
                const Vec3 pole = default_pole(s, w0, l);
                const Quat end_before = w0.rot(lj.end);
                const IkResult r = solve_two_bone(s, p, l, target, pole);
                CHECK(r.reached, "%s IK %s dir %zu at %.2f reach: off by %.4f m", label, s[lj.root].name.data(), k, frac, r.error);
                const WorldPose w = forward_kinematics(s, p);
                for (J j : {lj.root, lj.mid, lj.end})
                    CHECK(within_limits(s[j], p[j], 1e-6), "%s IK left %s outside limits", label, s[j].name.data());
                // The mid joint bends toward the pole.
                const Vec3 dir = normalize(target - a);
                const Vec3 m = w.pos(lj.mid) - a, pp = pole - a;
                CHECK(dot(m - dir * dot(m, dir), pp - dir * dot(pp, dir)) > 0, "%s IK %s bent away from the pole", label, s[lj.mid].name.data());
                if (within_limits(s[lj.end], w.rot(lj.mid).conjugate() * end_before, 1e-6))
                    CHECK(same_rot(w.rot(lj.end), end_before, 1e-9), "%s IK turned the %s", label, s[lj.end].name.data());
            }

        // Out of reach: the limb points straight at the target.
        {
            Pose p;
            const WorldPose w0 = forward_kinematics(s, p);
            const Vec3 a = w0.pos(lj.root);
            const Vec3 target = a + normalize(arm ? Vec3{0.3 * sx, -0.2, 1} : Vec3{0.1 * sx, -1, 0.3}) * (1.5 * reach);
            const IkResult r = solve_two_bone(s, p, l, target, default_pole(s, w0, l));
            const WorldPose w = forward_kinematics(s, p);
            CHECK(!r.reached, "%s IK claims an unreachable target", label);
            CHECK(near(length(w.pos(lj.end) - a), reach, 1e-4 * reach), "%s IK not stretched toward a far target", label);
            CHECK(dot(normalize(w.pos(lj.end) - a), normalize(target - a)) > 0.9999, "%s IK not aimed at a far target", label);
        }
    }

    // Foot pinning: drop the pelvis a fifth of the leg and the feet stay put, knees forward.
    {
        const Pose before;
        Pose p = before;
        p.root_offset = {0.03, -0.2 * s.landmarks.hip, 0.02};  // a fifth of leg length
        keep_feet_planted(s, p, before);
        const WorldPose w0 = forward_kinematics(s, before), w = forward_kinematics(s, p);
        for (J a : {J::AnkleL, J::AnkleR}) {
            CHECK(near3(w.pos(a), w0.pos(a), 1e-4), "%s crouch: %s slid (%.4f m)", label, s[a].name.data(), length(w.pos(a) - w0.pos(a)));
            CHECK(same_rot(w.rot(a), w0.rot(a), 1e-6), "%s crouch: %s turned (dorsiflexion %.1f)", label, s[a].name.data(), to_angles(p[a]).x);
        }
        CHECK(w.pos(J::KneeL).z > w.pos(J::AnkleL).z && w.pos(J::KneeR).z > w.pos(J::AnkleR).z, "%s crouch: knees not forward", label);
        // A pinned hand stays put while the chest turns.
        Pose q;
        q[J::ShoulderL] = from_angles({-30, 0, 10});
        q[J::ElbowL] = from_angles({-70, 0, 0});  // bent, so there's slack to follow the chest
        const Pin hand = capture_pin(forward_kinematics(s, q), Limb::ArmL);
        q[J::Chest] = clamp_to_limits(s[J::Chest], from_angles({10, 20, 5}));
        CHECK(apply_pin(s, q, hand).reached, "%s pinned hand lost", label);
    }
}

static void check_files() {
    const Skeleton s = build_rest_skeleton(preset(Preset::HeroFemale));

    // Figure.
    BodyParams b = preset(Preset::HeroMale);
    b.mass = 0.73; b.neck = 1.1;
    const BodyParams b2 = figure_from_json(figure_to_json(b));
    CHECK(b2.stature_cm == b.stature_cm && b2.heads == b.heads && b2.age == b.age && b2.build == b.build &&
          b2.mass == b.mass && b2.legs == b.legs && b2.arms == b.arms && b2.neck == b.neck &&
          b2.shoulders == b.shoulders && b2.hips == b.hips, "figure round trip");

    // Pose: exact round trip, by name.
    Pose p;
    for (int i = 1; i < kJointCount; ++i)
        p.rotation[i] = clamp_to_limits(s.joints[i], Quat{1 + wave(i, 5), 0.5 * wave(i, 6), 0.5 * wave(i, 7), 0.5 * wave(i, 8)}.normalized());
    p.rotation[0] = from_angles({0, 35, 0});
    p.root_offset = {0.1, -0.2, 0.05};
    const Pose p2 = pose_from_json(s, pose_to_json(s, p));
    bool same = near3(p2.root_offset, p.root_offset, 1e-12);
    for (int i = 0; i < kJointCount; ++i) same = same && same_rot(p2.rotation[i], p.rotation[i], 1e-9);
    CHECK(same, "pose round trip");

    // A pose applies to any figure: same rotations on a child.
    const Skeleton child = build_rest_skeleton(preset(Preset::Child6));
    const Pose pc = pose_from_json(child, pose_to_json(s, p));
    CHECK(same_rot(pc[J::ElbowL], p[J::ElbowL], 1e-9), "pose doesn't carry to another figure");

    // Forgiving reads: unknown joints ignored, missing joints at rest, out-of-range clamped.
    const Pose p3 = pose_from_json(s, R"({"format":"mannequin.pose","version":1,
        "joints":{"elbow.L":[0.7071067811865476,0.7071067811865476,0,0],"finger3.L":[1,0,0,0]}})");
    CHECK(same_rot(p3[J::ElbowL], Quat{}, 1e-9), "loaded pose not clamped (elbow bent backwards)");
    CHECK(same_rot(p3[J::KneeR], Quat{}, 1e-12) && p3.root_offset == Vec3{}, "missing joints not at rest");

    // Errors: wrong format, newer version, not JSON.
    auto throws = [](auto f) { try { f(); } catch (const FileError&) { return true; } return false; };
    CHECK(throws([&] { pose_from_json(s, R"({"format":"mannequin.figure","version":1})"); }), "wrong format accepted");
    CHECK(throws([&] { figure_from_json(R"({"format":"mannequin.figure","version":99})"); }), "newer version accepted");
    CHECK(throws([&] { scene_from_json("{not json"); }), "broken JSON accepted");
    CHECK(throws([&] { scene_from_json("[1,2]"); }), "non-object accepted");

    // Scene: two figures, lights, shots, style.
    Scene sc = default_scene();
    CHECK(sc.figures.size() == 1 && sc.lights.size() == 1 && sc.lights[0].casts_shadow, "default scene");
    Figure f2;
    f2.name = "Villain";
    f2.body = preset(Preset::HeroFemale);
    f2.pose = p;
    f2.placement = {{1.2, 0, -0.5}, 140};
    sc.figures.push_back(f2);
    Light fill; fill.position = {-2, 1.5, 1}; fill.intensity = 0.4; fill.color = {0.8, 0.85, 1};
    sc.lights.push_back(fill);
    sc.shots.push_back({"1A", {0.5, 0.4, 3}, {0, 1.2, 0}, 24, 12, 0, "2.39:1"});
    sc.style = Style::Cel;
    sc.ambient = 0.15;
    sc.line_weight = 2.5;
    sc.line_color = {0.2, 0.3, 0.9};
    sc.tones = 4;
    sc.view = Shot{"", {1, 1.5, 3}, {0, 1, 0}, 85, 5, 0, "4:3"};
    const Scene sc2 = scene_from_json(scene_to_json(sc));
    CHECK(sc2.figures.size() == 2 && sc2.lights.size() == 2 && sc2.shots.size() == 1, "scene round trip: counts");
    if (sc2.figures.size() == 2 && sc2.lights.size() == 2 && sc2.shots.size() == 1) {
        const Figure& g = sc2.figures[1];
        CHECK(g.name == "Villain" && g.body.heads == 9.0 && near3(g.placement.position, {1.2, 0, -0.5}, 0) &&
              g.placement.heading_deg == 140 && same_rot(g.pose[J::KneeL], p[J::KneeL], 1e-9), "scene round trip: figure");
        CHECK(sc2.lights[1].intensity == 0.4 && near3(sc2.lights[1].color, {0.8, 0.85, 1}, 0) && !sc2.lights[1].casts_shadow,
              "scene round trip: light");
        const Shot& sh = sc2.shots[0];
        CHECK(sh.name == "1A" && sh.focal_mm == 24 && sh.roll_deg == 12 && sh.aspect == "2.39:1" && near3(sh.eye, {0.5, 0.4, 3}, 0),
              "scene round trip: shot");
        CHECK(sc2.style == Style::Cel && sc2.ambient == 0.15, "scene round trip: style");
        CHECK(sc2.view && sc2.view->focal_mm == 85 && sc2.view->roll_deg == 5 && sc2.view->aspect == "4:3" &&
                  near3(sc2.view->eye, {1, 1.5, 3}, 1e-12),
              "scene round trip: view");
        CHECK(!scene_from_json(scene_to_json(Scene{})).view, "scene without a view");
        for (Style st : {Style::Shaded, Style::Ink, Style::ShadedInk, Style::Cel, Style::Blue}) {
            Scene one;
            one.style = st;
            CHECK(scene_from_json(scene_to_json(one)).style == st, "style %d round trip", int(st));
        }
        CHECK(sc2.line_weight == 2.5 && near3(sc2.line_color, {0.2, 0.3, 0.9}, 1e-12) && sc2.tones == 4,
              "scene round trip: ink settings");
    }

    // Through a real file.
    const auto path = std::filesystem::temp_directory_path() / "mannequin_selftest.mannequin";
    write_text(path, scene_to_json(sc));
    CHECK(scene_from_json(read_text(path)).figures.size() == 2, "scene file round trip");
    CHECK(!std::filesystem::exists(path.string() + ".tmp"), "save left a temp file");
    std::filesystem::remove(path);
}

// ── M2: mesh and camera ─────────────────────────────────────────────────────
static void check_anatomy();
static void check_mesh(const BodyParams& b, const char* label) {
    const Skeleton s = build_rest_skeleton(b);
    const Mesh m = build_mannequin_mesh(s, b);
    const Landmarks& L = s.landmarks;
    CHECK(!m.vertices.empty() && m.indices.size() % 3 == 0 && !m.parts.empty(), "%s: empty mesh", label);

    double lo = 1e9, hi = -1e9, maxX = 0;
    bool ok_idx = true, ok_w = true, ok_n = true;
    for (std::uint32_t i : m.indices) ok_idx = ok_idx && i < m.vertices.size();
    for (const MeshVertex& v : m.vertices) {
        double sum = 0;
        for (int k = 0; k < MeshVertex::kInfluences; ++k) {
            sum += v.weight[k];
            ok_w = ok_w && v.weight[k] >= 0 && v.weight[k] <= v.weight[0] && v.joint[k] >= 0 && v.joint[k] < kJointCount;
        }
        ok_w = ok_w && near(sum, 1.0, 1e-12);
        ok_n = ok_n && near(length(v.normal), 1.0, 1e-9);
        lo = std::min(lo, v.position.y); hi = std::max(hi, v.position.y); maxX = std::max(maxX, std::fabs(v.position.x));
    }
    CHECK(ok_idx, "%s: index out of range", label);
    CHECK(ok_w, "%s: bad joint weights", label);
    CHECK(ok_n, "%s: normals not unit length", label);
    CHECK(near(hi, L.crown, 1e-9), "%s: mesh top %.4f != stature %.4f", label, hi, L.crown);
    CHECK(lo >= -1e-9 && lo < 0.002, "%s: mesh doesn't stand on the floor (lowest %.4f)", label, lo);
    CHECK(maxX >= 0.5 * L.shoulder_width, "%s: shoulders not covered", label);

    // Every wooden part is closed (each edge used twice, once each way) and
    // wound outward; the action figure is one closed skin cut into parts by
    // joint, so it is checked whole, its edges matched by position.
    bool closed = true, outward = true;
    if (b.style == BodyStyle::Anatomical) {
        std::map<std::tuple<long, long, long>, std::uint32_t> at;
        auto id = [&](std::uint32_t i) {
            const Vec3& q = m.vertices[i].position;
            return at.try_emplace({std::lround(q.x * 1e7), std::lround(q.y * 1e7), std::lround(q.z * 1e7)},
                                  static_cast<std::uint32_t>(at.size())).first->second;
        };
        std::map<std::pair<std::uint32_t, std::uint32_t>, int> edges;
        double vol = 0;
        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3) {
            const std::uint32_t t[3] = {id(m.indices[i]), id(m.indices[i + 1]), id(m.indices[i + 2])};
            for (int e = 0; e < 3; ++e) ++edges[{t[e], t[(e + 1) % 3]}];
            vol += dot(m.vertices[m.indices[i]].position,
                       cross(m.vertices[m.indices[i + 1]].position, m.vertices[m.indices[i + 2]].position)) / 6;
        }
        for (const auto& [e, n] : edges) closed = closed && n == 1 && edges.count({e.second, e.first}) == 1;
        outward = vol > 0;
    }
    for (const MeshPart& p : m.parts) {
        if (b.style == BodyStyle::Anatomical) break;
        std::map<std::pair<std::uint32_t, std::uint32_t>, int> edges;
        double vol = 0;
        for (std::uint32_t i = p.first_index; i < p.first_index + p.index_count; i += 3) {
            const std::uint32_t t[3] = {m.indices[i], m.indices[i + 1], m.indices[i + 2]};
            for (int e = 0; e < 3; ++e) ++edges[{t[e], t[(e + 1) % 3]}];
            vol += dot(m.vertices[t[0]].position, cross(m.vertices[t[1]].position, m.vertices[t[2]].position)) / 6;
        }
        for (const auto& [e, n] : edges) closed = closed && n == 1 && edges.count({e.second, e.first}) == 1;
        outward = outward && vol > 0;
    }
    CHECK(closed, "%s: a part is not closed", label);
    CHECK(outward, "%s: a part is wound inside out", label);

    // Left and right are mirror images, vertex for vertex.
    std::map<std::tuple<long, long, long>, int> seen;
    auto key = [](Vec3 p) { return std::tuple<long, long, long>{std::lround(p.x * 1e6), std::lround(p.y * 1e6), std::lround(p.z * 1e6)}; };
    for (const MeshVertex& v : m.vertices) ++seen[key(v.position)];
    bool sym = true;
    for (const MeshVertex& v : m.vertices) {
        // Look in the neighbouring cells too, so rounding at a cell edge can't hide a match.
        const auto [kx, ky, kz] = key({-v.position.x, v.position.y, v.position.z});
        bool found = false;
        for (long dx = -1; dx <= 1 && !found; ++dx)
            for (long dy = -1; dy <= 1 && !found; ++dy)
                for (long dz = -1; dz <= 1 && !found; ++dz) found = seen.count({kx + dx, ky + dy, kz + dz}) > 0;
        sym = sym && found;
    }
    CHECK(sym, "%s: mesh not symmetric", label);

    // The mitten ends near the fingertip landmark; the foot is about foot-length long.
    double handLow = 1e9, footBack = 1e9, footFront = -1e9;
    for (const MeshVertex& v : m.vertices) {
        if (v.joint[0] == static_cast<int>(J::WristL)) handLow = std::min(handLow, v.position.y);
        if (v.joint[0] == static_cast<int>(J::AnkleL) && v.position.y < L.ankle * 0.5) footBack = std::min(footBack, v.position.z);
        if (v.joint[0] == static_cast<int>(J::ToeL)) footFront = std::max(footFront, v.position.z);
    }
    CHECK(near(handLow, L.fingertip, 0.012 * L.crown), "%s: mitten ends at %.3f, fingertip at %.3f", label, handLow, L.fingertip);
    CHECK(near(footFront - footBack, L.foot_length, 0.12 * L.foot_length), "%s: foot %.3f long, expected %.3f", label, footFront - footBack, L.foot_length);

    // Skinned at rest, nothing moves; posed, every vertex follows its joints
    // (rigidly, when it has one).
    Pose p;
    p[J::ElbowL] = from_angles({-90, 0, 0});
    p[J::Chest] = from_angles({15, 10, 0});
    const WorldPose w = forward_kinematics(s, p);
    const auto skin = skinning_matrices(s, w);
    bool rigid = true;
    for (const MeshVertex& v : m.vertices) {
        Vec3 posed{}, expect{};
        for (int k = 0; k < MeshVertex::kInfluences; ++k) {
            const int j = v.joint[k];
            posed = posed + skin[j].transform_point(v.position) * v.weight[k];
            expect = expect + (w.position[j] + w.rotation[j].rotate(v.position - s.rest_world(static_cast<J>(j)))) * v.weight[k];
        }
        rigid = rigid && near3(posed, expect, 1e-5);
    }
    CHECK(rigid, "%s: skinned vertices don't follow their joints", label);
}

static Vec3 project(const Camera& c, double aspect, const Vec3& p) {
    const Mat4 vp = c.projection(aspect) * c.view();
    const float* a = vp.m;
    const double x = a[0] * p.x + a[4] * p.y + a[8] * p.z + a[12], y = a[1] * p.x + a[5] * p.y + a[9] * p.z + a[13],
                 z = a[2] * p.x + a[6] * p.y + a[10] * p.z + a[14], w = a[3] * p.x + a[7] * p.y + a[11] * p.z + a[15];
    return {x / w, y / w, z / w};
}

static void check_camera() {
    CHECK(near(rad2deg(vertical_fov(50)), 26.99, 0.01), "50 mm vertical fov %.2f", rad2deg(vertical_fov(50)));
    CHECK(vertical_fov(24) > vertical_fov(50) && vertical_fov(50) > vertical_fov(135), "longer lens isn't narrower");

    Camera c;
    c.target = {0.2, 1.1, -0.3};
    c.distance = 3.5; c.yaw_deg = 30; c.pitch_deg = 15;
    CHECK(near(length(c.eye() - c.target), 3.5, 1e-9), "eye not at distance");
    CHECK(near3(project(c, 1.5, c.target), {0, 0, project(c, 1.5, c.target).z}, 1e-5), "target not at the centre");
    CHECK(near(dot(c.right(), c.up()), 0, 1e-12) && near(dot(c.right(), c.forward()), 0, 1e-12) && near(length(c.up()), 1, 1e-12),
          "camera basis not orthonormal");
    Camera front; front.target = {0, 1, 0};
    CHECK(front.eye().z > 0.5 && near(front.eye().x, 0, 1e-12), "yaw 0 is not in front of the figure");
    CHECK(project(front, 1, {0.3, 1, 0}).x > 0, "figure's left (+x) isn't on screen right when facing the camera");
    CHECK(project(front, 1, {0, 1.3, 0}).y > 0, "up isn't up on screen");

    // Roll: a Dutch tilt of 90 degrees turns the frame a quarter.
    Camera r = c; r.roll_deg = 90;
    CHECK(near(std::fabs(dot(r.right(), c.up())), 1, 1e-9), "roll 90 doesn't turn the frame a quarter");

    // Dolly zoom keeps the subject's size, plain zoom doesn't.
    const Vec3 top = c.target + c.up() * 0.5;
    const double before = project(c, 1.5, top).y;
    Camera dz = c; dz.set_focal(24, true);
    CHECK(near(project(dz, 1.5, dz.target + dz.up() * 0.5).y, before, 1e-4), "dolly zoom changed the subject size");
    Camera z = c; z.set_focal(100, false);
    CHECK(project(z, 1.5, top).y > before * 1.5, "zooming in didn't enlarge the subject");
    Camera clampc = c; clampc.set_focal(500);
    CHECK(clampc.focal_mm == kMaxFocalMm, "focal length not clamped");

    // Orbit and dolly limits.
    Camera o = c; o.orbit(10, 200);
    CHECK(o.pitch_deg == 89, "pitch not clamped");
    o.dolly(1e-6);
    CHECK(o.distance == 0.2, "dolly not clamped");
    Camera pn = c; pn.pan(0.4, -0.2);
    {
        const Vec3 q = project(pn, 1.5, c.target + c.right() * 0.4 - c.up() * 0.2);
        CHECK(near3(pn.eye() - pn.target, c.eye() - c.target, 1e-9) && near(q.x, 0, 1e-5) && near(q.y, 0, 1e-5),
              "pan doesn't move eye and target together");
    }

    // Framing a standing figure keeps the whole box in view, at every lens.
    for (double f : {18.0, 35.0, 50.0, 85.0, 200.0}) {
        Camera fc; fc.focal_mm = f; fc.pitch_deg = 5;
        const Vec3 lo{-0.25, 0, -0.15}, hi{0.25, 1.76, 0.15};
        fc.frame(lo, hi, 16.0 / 9);
        bool inside = true;
        for (int k = 0; k < 8; ++k) {
            const Vec3 corner{k & 1 ? hi.x : lo.x, k & 2 ? hi.y : lo.y, k & 4 ? hi.z : lo.z};
            const Vec3 q = project(fc, 16.0 / 9, corner);
            inside = inside && std::fabs(q.x) <= 1 && std::fabs(q.y) <= 1;
        }
        CHECK(inside, "framing at %.0f mm leaves the figure out of frame", f);
    }
}

// ── M3: picking, editing, undo, pose presets ────────────────────────────────
static void check_picking() {
    const BodyParams b = preset(Preset::AdultMale);
    const Skeleton s = build_rest_skeleton(b);
    const Mesh m = build_mannequin_mesh(s, b);
    const Pose rest;
    auto shoot = [&](const Placement& place, Vec3 figure_point) {
        // From 3 m in front of the figure (its +z), straight at the point.
        const Vec3 target = place.to_world(figure_point);
        const Vec3 origin = place.to_world(figure_point + Vec3{0, 0, 3});
        return pick(s, m, rest, place, Ray{origin, normalize(target - origin)});
    };
    const Landmarks& L = s.landmarks;
    for (const Placement& place : {Placement{}, Placement{{1.5, 0, -2}, 130}}) {
        CHECK(shoot(place, {0, L.chin + 0.5 * (L.crown - L.chin), 0}).joint == int(J::Head), "pick head");
        CHECK(shoot(place, {0, s.rest_world(J::Chest).y + 0.03, 0}).joint == int(J::Chest), "pick chest");
        CHECK(shoot(place, {s.rest_world(J::WristL).x, L.wrist - 0.4 * (L.wrist - L.fingertip), 0}).joint == int(J::WristL), "pick left hand");
        CHECK(shoot(place, {s.rest_world(J::KneeR).x, 0.5 * (L.hip + L.knee), 0}).joint == int(J::HipR), "pick right thigh");
        CHECK(shoot(place, {s.rest_world(J::ShoulderL).x, L.shoulder + 0.01, 0}).joint == int(J::ShoulderL), "shoulder ball selects the shoulder");
        CHECK(shoot(place, {0.6, 1.0, 0}).joint == -1, "pick in empty space hit something");
        const Hit h = shoot(place, {0, L.chin + 0.5 * (L.crown - L.chin), 0});
        CHECK(near(place.to_figure(h.point).z, 0.42 * (L.crown - L.chin) + 0.03 * (L.crown - L.chin), 0.01), "pick point not on the face (%.3f)", place.to_figure(h.point).z);
    }
    // A posed figure: the bent forearm is where FK says.
    Pose p;
    p[J::ShoulderL] = from_angles({-90, 0, 0});
    const WorldPose w = forward_kinematics(s, p);
    const Vec3 mid = (w.pos(J::ElbowL) + w.pos(J::WristL)) * 0.5;
    const Hit h = pick(s, m, p, Placement{}, Ray{mid + Vec3{0, 2, 0}, {0, -1, 0}});
    CHECK(h.joint == int(J::ElbowL), "pick posed forearm (got %d)", h.joint);

    // Camera rays go through the projected point.
    Camera c; c.target = {0, 1, 0}; c.distance = 3; c.yaw_deg = 25; c.pitch_deg = 10; c.focal_mm = 35;
    const Vec3 pt{0.3, 1.4, 0.1};
    const Vec3 ndc = c.project(1.6, pt);
    const Ray r = c.ray(1.6, ndc.x, ndc.y);
    CHECK(length(cross(r.dir, normalize(pt - r.origin))) < 1e-6, "camera ray misses the projected point");
}

static void check_editing() {
    const BodyParams b = preset(Preset::AdultFemale);
    const Skeleton s = build_rest_skeleton(b);

    // Rotating about a joint's own axis is a plain angle change, and limits hold.
    Pose p;
    WorldPose w = forward_kinematics(s, p);
    rotate_joint(s, p, J::ElbowL, joint_axes(w, J::ElbowL)[0], deg2rad(-40));
    CHECK(near3(to_angles(p[J::ElbowL]), {-40, 0, 0}, 1e-9), "elbow ring turn");
    rotate_joint(s, p, J::ElbowL, joint_axes(forward_kinematics(s, p), J::ElbowL)[0], deg2rad(90));
    CHECK(near3(to_angles(p[J::ElbowL]), {0, 0, 0}, 1e-9), "elbow ring turned past its limit");
    rotate_joint(s, p, J::ElbowL, {0, 0, 1}, deg2rad(30));
    CHECK(within_limits(s[J::ElbowL], p[J::ElbowL]), "off-axis turn broke the elbow hinge");
    // The root turns freely.
    rotate_joint(s, p, J::Pelvis, {0, 1, 0}, deg2rad(200));
    CHECK(near(std::fabs(to_angles(p[J::Pelvis]).y), 160, 1e-6), "root turn");
    // A turn in a rotated parent frame: chest turned, then the head nods about the world x axis.
    Pose q;
    q[J::Chest] = from_angles({0, 20, 0});
    rotate_joint(s, q, J::Head, joint_axes(forward_kinematics(s, q), J::Head)[0], deg2rad(15));
    CHECK(near3(to_angles(q[J::Head]), {15, 0, 0}, 1e-9), "nod in a turned frame");

    w = forward_kinematics(s, q);
    for (int i = 0; i < kJointCount; ++i) {
        const auto ax = joint_axes(w, static_cast<J>(i));
        CHECK(near(dot(ax[0], ax[1]), 0, 1e-12) && near(dot(ax[1], ax[2]), 0, 1e-12) && near(length(cross(ax[0], ax[1]) - ax[2]), 0, 1e-12),
              "joint axes not a right-handed frame at %s", s.joints[i].name.data());
    }

    // Limbs and resets.
    for (int i = 0; i < kJointCount; ++i) {
        const auto limb = limb_of(static_cast<J>(i));
        CHECK(std::find(limb.begin(), limb.end(), static_cast<J>(i)) != limb.end(), "limb_of(%s) leaves it out", s.joints[i].name.data());
    }
    CHECK(limb_of(J::ThumbR).size() == 5 && limb_of(J::KneeL).size() == 4 && limb_of(J::Neck).size() == 4, "limb sizes");
    Pose r = pose_preset(s, build_mannequin_mesh(s, b), PosePreset::Running);
    const auto arm = limb_of(J::ElbowL);
    reset_joints(r, arm);
    CHECK(same_rot(r[J::ShoulderL], Quat{}, 1e-12) && !same_rot(r[J::ShoulderR], Quat{}, 1e-3), "reset limb");
    reset_all(r);
    CHECK(same_rot(r[J::KneeR], Quat{}, 1e-12) && r.root_offset == Vec3{}, "reset all");
}

static void check_history() {
    History<int> h(0);
    CHECK(!h.can_undo() && !h.can_redo(), "fresh history");
    h.commit(1);
    h.commit(2, "slider");
    h.commit(3, "slider");
    h.commit(4, "slider");  // one step: 1 -> 4
    CHECK(h.current() == 4, "history current");
    CHECK(h.undo() && h.current() == 1, "merged run undoes in one step");
    CHECK(h.redo() && h.current() == 4, "redo");
    h.seal();
    h.commit(5, "slider");
    CHECK(h.undo() && h.current() == 4, "seal starts a new step");
    h.commit(6);
    CHECK(!h.can_redo(), "commit clears redo");
    CHECK(h.undo() && h.undo() && h.undo() && h.current() == 0 && !h.undo(), "undo to the start");
}

static void check_pose_presets() {
    for (Preset bp : {Preset::AdultMale, Preset::Child6, Preset::HeroFemale, Preset::Elderly}) {
        const BodyParams b = preset(bp);
        const Skeleton s = build_rest_skeleton(b);
        const Mesh m = build_mannequin_mesh(s, b);
        const std::string body(preset_name(bp));
        for (PosePreset pp : kPosePresets) {
            const Pose p = pose_preset(s, m, pp);
            const std::string label = body + " / " + std::string(pose_preset_name(pp));
            for (int i = 1; i < kJointCount; ++i)
                CHECK(within_limits(s.joints[i], p.rotation[i], 1e-6), "%s: %s outside limits", label.c_str(), s.joints[i].name.data());
            const WorldPose w = forward_kinematics(s, p);
            const double lo = lowest_point(s, m, p);
            const double S = s.landmarks.crown;
            if (pp == PosePreset::Sitting) {
                CHECK(near(std::min(w.pos(J::AnkleL).y, w.pos(J::AnkleR).y), s.rest_world(J::AnkleL).y, 1e-9), "%s: feet not on the floor", label.c_str());
                CHECK(near(w.pos(J::HipL).y, s.landmarks.knee, 0.03 * S), "%s: seat not at knee height", label.c_str());
                CHECK(w.pos(J::KneeL).z > w.pos(J::HipL).z + 0.5 * (s.landmarks.hip - s.landmarks.knee), "%s: thighs not forward", label.c_str());
            } else {
                CHECK(near(lo, 0, 1e-5), "%s: not on the floor (lowest %.4f)", label.c_str(), lo);
            }
            double top = -1;
            for (int i = 0; i < kJointCount; ++i) top = std::max(top, w.position[i].y);
            switch (pp) {
            case PosePreset::Standing: CHECK(top > 0.85 * S, "%s: not standing tall", label.c_str()); break;
            case PosePreset::Walking: CHECK(w.pos(J::AnkleL).z > w.pos(J::AnkleR).z + 0.05 * S, "%s: left foot not forward", label.c_str()); break;
            case PosePreset::Lying: CHECK(top < 0.25 * S, "%s: not lying down (top %.2f)", label.c_str(), top);
                CHECK(w.pos(J::Head).z < w.pos(J::Pelvis).z && near(w.pos(J::Head).y, w.pos(J::Pelvis).y, 0.15 * S), "%s: not on the back", label.c_str()); break;
            case PosePreset::Kneeling: CHECK(w.pos(J::KneeL).y < 0.1 * S && w.pos(J::Head).y > 0.6 * S, "%s: not upright on the knees", label.c_str()); break;
            case PosePreset::Crouching: CHECK(w.pos(J::Pelvis).y < 0.4 * S, "%s: not crouched", label.c_str()); break;
            case PosePreset::Reaching: CHECK(w.pos(J::WristR).y > s.landmarks.crown, "%s: hand not above the head", label.c_str()); break;
            default: break;
            }
        }
    }
}

// ── M4: storyboard camera ───────────────────────────────────────────────────
static void check_storyboard() {
    const BodyParams b = preset(Preset::AdultMale);
    const Skeleton s = build_rest_skeleton(b);
    const Mesh m = build_mannequin_mesh(s, b);
    const Pose p = pose_preset(s, m, PosePreset::Standing);
    const double aspect = 16.0 / 9;
    const double H = s.landmarks.crown - s.landmarks.chin;

    // Orthographic camera: rays are parallel, the frame is ortho_height tall.
    {
        Camera c; c.target = {0, 1, 0}; c.distance = 10; c.ortho_height = 2; c.yaw_deg = 30;
        CHECK(near(c.project(aspect, c.target + c.up() * 1.0).y, 1, 1e-5), "ortho frame height");
        CHECK(near(length(c.ray(aspect, 0.7, -0.4).dir - c.forward()), 0, 1e-12), "ortho rays not parallel");
        const Vec3 pt{0.3, 1.2, 0.1};
        const Vec3 n = c.project(aspect, pt);
        const Ray r = c.ray(aspect, n.x, n.y);
        CHECK(length(cross(r.dir, pt - r.origin)) < 1e-5, "ortho ray misses its point");
        CHECK(near(c.metres_per_pixel(pt, 500), 2.0 / 500, 1e-12), "ortho metres per pixel");
        c.dolly(0.5);
        CHECK(near(c.ortho_height, 1, 1e-12), "ortho dolly scales the view");
    }

    // Every size, height and facing keeps its points in frame; closer sizes show a bigger head.
    for (ShotFacing f : kShotFacings)
        for (ShotHeight h : kShotHeights) {
            double last_head = 0;
            for (int i = int(std::size(kShotSizes)) - 1; i >= 0; --i) {
                const ShotSize size = kShotSizes[i];
                Camera c;
                frame_shot(c, s, m, p, Placement{}, size, h, f, false, aspect);
                bool inside = true;
                for (const Vec3& q : shot_points(s, m, p, Placement{}, size)) {
                    const Vec3 n = c.project(aspect, q);
                    inside = inside && std::fabs(n.x) <= 1.0001 && std::fabs(n.y) <= 1.0001 && n.z > -1 && n.z < 1;
                }
                CHECK(inside, "%s %s %s: figure out of frame", std::string(shot_size_name(size)).c_str(),
                      std::string(shot_height_name(h)).c_str(), std::string(shot_facing_name(f)).c_str());
                const WorldPose w = forward_kinematics(s, p);
                const double head = length(c.project(aspect, {0, s.landmarks.crown, 0}) - c.project(aspect, {0, s.landmarks.chin, 0}));
                // (From straight above or below the head foreshortens away, so only for the usual heights.)
                if (h == ShotHeight::EyeLevel || h == ShotHeight::Low || h == ShotHeight::High)
                    CHECK(head > last_head * 0.999, "%s %s %s: head not bigger than the wider size", std::string(shot_size_name(size)).c_str(),
                          std::string(shot_height_name(h)).c_str(), std::string(shot_facing_name(f)).c_str());
                last_head = head;
                (void)w;
            }
        }
    {
        Camera c;
        frame_shot(c, s, m, p, Placement{}, ShotSize::Medium, ShotHeight::Low, ShotFacing::Back, true, aspect);
        CHECK(c.eye().z < c.target.z && c.eye().y < c.target.y && c.roll_deg == kDutchDeg, "low back dutch shot");
        frame_shot(c, s, m, p, Placement{{2, 0, 1}, 90}, ShotSize::Full, ShotHeight::BirdsEye, ShotFacing::Front, false, aspect);
        // Facing a figure turned 90 degrees (looking down +x): the camera is on its +x side, above.
        CHECK(c.eye().x > c.target.x + 0.1 && std::fabs(c.eye().z - c.target.z) < 1e-9 && c.eye().y > c.target.y + 1, "front shot of a turned figure");
        frame_shot(c, s, m, p, Placement{}, ShotSize::Full, ShotHeight::EyeLevel, ShotFacing::Profile, false, aspect);
        CHECK(std::fabs(c.forward().z) < 1e-9 && c.eye().x > 0, "profile looks across the figure, from its left");
        // Fitting inside a 2.39:1 guide.
        const Rect r = frame_rect(aspect, 2.39);
        frame_shot(c, s, m, p, Placement{}, ShotSize::Full, ShotHeight::EyeLevel, ShotFacing::Front, false, aspect);
        Camera g = c;
        g.fit(shot_points(s, m, p, Placement{}, ShotSize::Full), aspect, 0.86, r.x1, r.y1);
        bool inside = true;
        for (const Vec3& q : shot_points(s, m, p, Placement{}, ShotSize::Full)) {
            const Vec3 n = g.project(aspect, q);
            inside = inside && std::fabs(n.y) <= r.y1 + 1e-4 && std::fabs(n.x) <= r.x1 + 1e-4;
        }
        CHECK(inside, "fit inside a 2.39:1 guide");
    }

    // Orthographic views square to the figure.
    for (OrthoView v : {OrthoView::Front, OrthoView::Side, OrthoView::Back, OrthoView::Top}) {
        Camera c;
        frame_ortho(c, s, m, p, Placement{{0.5, 0, 0}, 30}, v, aspect);
        CHECK(c.ortho(), "%s view not orthographic", std::string(ortho_view_name(v)).c_str());
        const Vec3 crown = Placement{{0.5, 0, 0}, 30}.to_world({0, s.landmarks.crown, 0});
        const Vec3 n = c.project(aspect, crown);
        CHECK(std::fabs(n.x) <= 1 && std::fabs(n.y) <= 1, "%s view: crown out of frame", std::string(ortho_view_name(v)).c_str());
    }
    {
        Camera c;
        frame_ortho(c, s, m, p, Placement{}, OrthoView::Front, aspect);
        CHECK(near(c.forward().z, -1, 1e-9), "front view looks straight at the front");
        CHECK(near(c.ortho_height, s.landmarks.crown / 0.9, 0.02), "front view height %.3f", c.ortho_height);
    }

    // Frame guides.
    {
        const Rect lb = frame_rect(aspect, 2.39);
        CHECK(near(lb.x1, 1, 1e-12) && near(lb.y1, aspect / 2.39, 1e-12), "letterbox");
        const Rect pb = frame_rect(aspect, 1.0, kTitleSafe);
        CHECK(near(pb.y1, kTitleSafe, 1e-12) && near(pb.x1, kTitleSafe / aspect, 1e-12), "pillarbox, title safe");
        const Rect off = frame_rect(aspect, 0);
        CHECK(off.x0 == -1 && off.y1 == 1, "no guide is the whole view");
        const Mat4 cm = crop_matrix(lb);
        CHECK(near3(cm.transform_point({lb.x1, lb.y1, 0}), {1, 1, 0}, 1e-6) && near3(cm.transform_point({lb.x0, lb.y0, 0}), {-1, -1, 0}, 1e-6),
              "crop matrix maps the frame to the view");
    }

    // Shots.
    CHECK(shot_name(0) == "1A" && shot_name(25) == "1Z" && shot_name(26) == "2A", "shot names");
    {
        Camera c; c.target = {0.2, 1.1, -0.3}; c.distance = 3.2; c.yaw_deg = -35; c.pitch_deg = 12; c.roll_deg = 15; c.focal_mm = 35;
        const Camera back = camera_from_shot(shot_from_camera(c, "1A", "16:9"));
        CHECK(near3(back.eye(), c.eye(), 1e-9) && near3(back.target, c.target, 1e-12) && back.focal_mm == 35 && back.roll_deg == 15,
              "shot round trip");
    }

    // Measuring.
    {
        const Measurement me = measure({0, 0, 0}, {0, 2 * H, 0}, H);
        CHECK(near(me.heads, 2, 1e-12) && near(me.angle_deg, 90, 1e-12), "measure vertical");
        const Measurement mh = measure({0, 1, 0}, {0.3, 1, 0.4}, H);
        CHECK(near(mh.metres, 0.5, 1e-12) && near(mh.angle_deg, 0, 1e-12), "measure horizontal");
    }

    // Landmark levels, top to bottom, in the order an artist expects.
    {
        const auto lv = landmark_levels(s);
        auto at = [&](std::string_view n) { for (const Level& l : lv) if (l.name == n) return l.height; return -1.0; };
        CHECK(lv.front().name == "crown" && at("chin") > at("nipples") && at("nipples") > at("navel") && at("navel") > at("crotch") &&
              at("crotch") > at("fingertips") && at("fingertips") > at("knee") && at("knee") > at("ankle"), "landmark order");
        CHECK(near(at("chin") - at("nipples"), H, 1e-12), "nipples a head below the chin");
        CHECK(near(at("crotch") / s.landmarks.crown, 0.47, 0.04), "crotch at about half the height (%.3f)", at("crotch") / s.landmarks.crown);
    }

    // Box mode: one box per part, each enclosing its part, outward.
    {
        const Mesh bx = build_box_mesh(m);
        CHECK(bx.parts.size() == m.parts.size() && bx.vertices.size() == 24 * m.parts.size(), "box mesh size");
        bool ok = true;
        for (std::size_t k = 0; k < bx.parts.size(); ++k) {
            const MeshPart& bp = bx.parts[k];
            double vol = 0;
            for (std::uint32_t i = bp.first_index; i < bp.first_index + bp.index_count; i += 3)
                vol += dot(bx.vertices[bx.indices[i]].position, cross(bx.vertices[bx.indices[i + 1]].position, bx.vertices[bx.indices[i + 2]].position)) / 6;
            ok = ok && vol > 0 && bp.pick == m.parts[k].pick && bx.vertices[bp.first_vertex].joint[0] == int(m.parts[k].joint);
        }
        CHECK(ok, "box mesh parts");
    }
}

// ── M5: lights and styles ───────────────────────────────────────────────────
static void check_lighting() {
    // Angles <-> positions round trip, for any facing.
    for (double facing : {0.0, 90.0, -135.0})
        for (double az : {-170.0, -40.0, 0.0, 55.0, 150.0})
            for (double el : {-30.0, 0.0, 35.0, 80.0}) {
                const Vec3 c{0.3, 0.9, -0.2};
                const Vec3 p = light_position(c, facing, {az, el, 2.5});
                const LightAngles a = light_angles(c, facing, p);
                CHECK(near(a.azimuth_deg, az, 1e-9) && near(a.elevation_deg, el, 1e-9) && near(a.distance, 2.5, 1e-9),
                      "light angles round trip (facing %g, az %g, el %g)", facing, az, el);
            }
    // Azimuth 0 is in front of the figure, +90 on its left (+x when facing +z).
    CHECK(near3(light_position({}, 0, {0, 0, 2}), {0, 0, 2}, 1e-12), "light in front");
    CHECK(near3(light_position({}, 0, {90, 0, 2}), {2, 0, 0}, 1e-12), "light on the figure's left");
    CHECK(near3(light_position({}, 90, {0, 0, 2}), {2, 0, 0}, 1e-12), "light follows the facing");
    CHECK(light_position({}, 0, {0, 90, 2}).y > 1.999, "light overhead");

    // Presets: 1 to 4 lights, only the first casts the shadow, all above the floor.
    const Figure f = default_scene().figures.front();
    const double S = build_rest_skeleton(f.body).landmarks.crown;
    const Vec3 c = light_center(f, S);
    CHECK(near(c.y, 0.55 * S, 1e-12), "light center at mid figure");
    for (LightPreset p : kLightPresets) {
        const LightRig rig = light_preset(p, c, 30, S);
        bool ok = !rig.lights.empty() && int(rig.lights.size()) <= kMaxLights && rig.ambient > 0 && rig.ambient < 0.5;
        for (std::size_t i = 0; i < rig.lights.size(); ++i) {
            const Light& l = rig.lights[i];
            ok = ok && l.casts_shadow == (i == 0) && l.position.y > 0.05 && l.intensity > 0 && l.on;
        }
        CHECK(ok, "light preset %s", std::string(light_preset_name(p)).c_str());
    }
    {
        // Rembrandt keys from high on the side; rim lights stand behind; the footlight is below centre.
        const auto front = [&](const Light& l) { return light_angles(c, 30, l.position); };
        const LightRig rem = light_preset(LightPreset::Rembrandt, c, 30, S);
        CHECK(front(rem.lights[0]).elevation_deg > 30 && std::fabs(front(rem.lights[0]).azimuth_deg) > 30, "Rembrandt key");
        const LightRig rim = light_preset(LightPreset::Rim, c, 30, S);
        CHECK(std::fabs(front(rim.lights[0]).azimuth_deg) > 120 && std::fabs(front(rim.lights[1]).azimuth_deg) > 120,
              "rim lights behind");
        const LightRig below = light_preset(LightPreset::Below, c, 30, S);
        CHECK(front(below.lights[0]).elevation_deg < -10, "footlight below");
        CHECK(default_scene().lights.size() == 1 && default_scene().lights[0].casts_shadow, "default scene: one key light");
    }

    // Shadow camera: the whole figure (inside the radius) lands in the map,
    // between near and far, and nearer points get smaller depth.
    {
        const Vec3 light = light_position(c, 0, {40, 35, 3});
        const Mat4 m = shadow_matrix(light, c, 0.6 * S);
        auto clip = [&](const Vec3& p) {
            const float* a = m.m;
            const double x = a[0] * p.x + a[4] * p.y + a[8] * p.z + a[12], y = a[1] * p.x + a[5] * p.y + a[9] * p.z + a[13];
            const double z = a[2] * p.x + a[6] * p.y + a[10] * p.z + a[14], w = a[3] * p.x + a[7] * p.y + a[11] * p.z + a[15];
            return Vec3{x / w, y / w, z / w};
        };
        bool inside = true;
        for (double dx : {-1.0, 1.0})
            for (double dy : {-1.0, 1.0})
                for (double dz : {-1.0, 1.0}) {
                    const Vec3 q = clip(c + Vec3{dx, dy, dz} * (0.6 * S / std::sqrt(3.0)));
                    inside = inside && std::fabs(q.x) <= 1 && std::fabs(q.y) <= 1 && q.z > -1 && q.z < 1;
                }
        CHECK(inside, "shadow camera holds the figure");
        CHECK(near(clip(c).x, 0, 1e-6) && near(clip(c).y, 0, 1e-6), "shadow camera aims at the figure");
        const Vec3 toward = normalize(light - c);
        CHECK(clip(c + toward * 0.3).z < clip(c).z && clip(c).z < clip(c - toward * 0.3).z, "shadow depth order");
        const Mat4 top = shadow_matrix(c + Vec3{0, 4, 0}, c, 1.0);   // straight down still works
        bool finite = true;
        for (float v : top.m) finite = finite && std::isfinite(v);
        CHECK(finite, "shadow camera from overhead");
    }

    // Cel tones: steps, monotonic, never black, full light is 1.
    for (int tones : {2, 3, 4}) {
        std::set<double> levels;
        double prev = 0;
        bool mono = true;
        for (int i = 0; i <= 200; ++i) {
            const double t = cel_tone(i / 200.0, tones);
            mono = mono && t >= prev;
            prev = t;
            levels.insert(t);
        }
        CHECK(mono && int(levels.size()) == tones, "cel %d tones: %zu levels", tones, levels.size());
        CHECK(near(cel_tone(1.0, tones), 1.0, 1e-12) && cel_tone(0, tones) > 0.2 && cel_tone(5, tones) == 1.0, "cel range");
    }
    CHECK(cel_tone(0.5, 1) == cel_tone(0.5, 2) && cel_tone(0.5, 9) == cel_tone(0.5, 4), "cel tones clamp to 2..4");
}

// ── M6: files ───────────────────────────────────────────────────────────────
// ── The action figure ───────────────────────────────────────────────────────
static void check_anatomy() {
    // The switch changes the body; the rig keeps its spine, heights and limb
    // lengths, and only sets the shoulders and hips where the figure has them.
    BodyParams male = preset(Preset::AdultMale), female = preset(Preset::AdultFemale);
    male.style = female.style = BodyStyle::Anatomical;
    const Skeleton sm = build_rest_skeleton(male), sf = build_rest_skeleton(female);
    BodyParams wooden = male;
    wooden.style = BodyStyle::Wooden;
    const Skeleton sw = build_rest_skeleton(wooden);
    bool same_rig = true;
    for (J j : {J::Pelvis, J::Abdomen, J::Chest, J::Neck, J::Head, J::ClavicleL, J::ClavicleR})
        same_rig = same_rig && near3(sm.rest_world(j), sw.rest_world(j), 0);
    for (J j : {J::ElbowL, J::WristL, J::KneeL, J::AnkleL, J::ToeL, J::ElbowR, J::WristR, J::KneeR, J::AnkleR, J::ToeR})
        same_rig = same_rig && near(length(sm[j].offset), length(sw[j].offset), 1e-12);
    same_rig = same_rig && near(sm.landmarks.crown, sw.landmarks.crown, 0) && near(sm.landmarks.hip, sw.landmarks.hip, 0);
    CHECK(same_rig, "body style keeps the spine and limb lengths");
    const Mesh mm = build_mannequin_mesh(sm, male), mf = build_mannequin_mesh(sf, female), mw = build_mannequin_mesh(sw, wooden);
    CHECK(mm.vertices.size() != mw.vertices.size(), "action figure is its own mesh");

    // Breasts: the female chest reaches further forward, relative to its depth at the back.
    auto chest_reach = [](const Mesh& m) {
        double front = -1e9, back = 1e9;
        for (const MeshVertex& v : m.vertices)
            if (v.joint[0] == int(J::Chest)) front = std::max(front, v.position.z), back = std::min(back, v.position.z);
        return front / -back;
    };
    CHECK(chest_reach(mf) > chest_reach(mm) * 1.05, "female chest forms (%.2f vs %.2f)", chest_reach(mf), chest_reach(mm));

    // One smooth skin: the joints blend (shoulders, elbows, hips, knees).
    int blended = 0;
    for (const MeshVertex& v : mm.vertices) blended += v.weight[1] > 0.2;
    CHECK(blended > int(mm.vertices.size() / 10), "action figure is skinned smoothly (%d blended vertices)", blended);
    CHECK(mm.vertices.size() == mf.vertices.size(), "male and female share one mesh");

    // Saved and read back.
    const BodyParams g = figure_from_json(figure_to_json(female));
    CHECK(g.style == BodyStyle::Anatomical && g.build == female.build, "body style round trip");
    CHECK(figure_from_json(figure_to_json(BodyParams{})).style == BodyStyle::Wooden, "wooden is the default");

    // The 8-head ideal (Loomis): navel at 3 heads, crotch at 4; the man about
    // 2 1/3 heads across the shoulders, the woman 2 across the shoulders,
    // 1 at the waist and about 1 1/2 at the hips.
    for (Preset p : {Preset::IdealMale, Preset::IdealFemale}) {
        BodyParams b = preset(p);
        b.style = BodyStyle::Anatomical;
        const Skeleton s = build_rest_skeleton(b);
        const Mesh mesh = build_mannequin_mesh(s, b);
        const double S = s.landmarks.crown, H = S / b.heads;
        // The widest point of the body (arms below the shoulder left out) at a
        // height given in heads from the crown, from a slice through the triangles.
        auto width = [&](double heads) {
            const double y = S - heads * H;
            double w = 0;
            for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
                const int j = mesh.vertices[mesh.indices[t]].joint[0];
                if ((j >= int(J::ElbowL) && j <= int(J::ThumbL)) || (j >= int(J::ElbowR) && j <= int(J::ThumbR))) continue;
                for (int e = 0; e < 3; ++e) {
                    const Vec3 a = mesh.vertices[mesh.indices[t + e]].position;
                    const Vec3 c = mesh.vertices[mesh.indices[t + (e + 1) % 3]].position;
                    if ((a.y - y) * (c.y - y) > 0 || a.y == c.y) continue;
                    w = std::max(w, std::fabs(a.x + (c.x - a.x) * (y - a.y) / (c.y - a.y)));
                }
            }
            return 2 * w / H;
        };
        auto widest = [&](double from, double to) {
            double w = 0;
            for (double h = from; h <= to; h += 0.05) w = std::max(w, width(h));
            return w;
        };
        auto narrowest = [&](double from, double to) {
            double w = 1e9;
            for (double h = from; h <= to; h += 0.05) w = std::min(w, width(h));
            return w;
        };
        const bool man = p == Preset::IdealMale;
        const char* n = man ? "ideal male" : "ideal female";
        CHECK(near(b.heads, 8.0, 1e-9), "%s: not 8 heads", n);
        CHECK(near((S - s.rest_world(J::Abdomen).y) / H, 3.0, 0.2), "%s: navel at %.2f heads", n, (S - s.rest_world(J::Abdomen).y) / H);
        const double crotch = (S - (s.landmarks.hip - 0.045 * S)) / H;
        CHECK(near(crotch, 4.0, 0.15), "%s: crotch at %.2f heads", n, crotch);
        const double sh = widest(1.3, 1.7), waist = narrowest(2.9, 3.4), hips = widest(3.5, 4.1);
        CHECK(near(sh, man ? 2.33 : 2.0, 0.15), "%s: shoulders %.2f heads wide", n, sh);
        CHECK(near(waist, man ? 1.15 : 1.0, 0.15), "%s: waist %.2f heads wide", n, waist);
        CHECK(near(hips, man ? 1.5 : 1.55, 0.15), "%s: hips %.2f heads wide", n, hips);
    }
}

// ── Non-photo blue and print export ─────────────────────────────────────────
static void check_print() {
    // Blue tones: white in full light, never darker than kNonPhotoBlue, and
    // never darker as the light grows.
    for (int tones = 2; tones <= 4; ++tones) {
        CHECK(blue_tone(1.0, tones) == 0 && blue_tone(2.0, tones) == 0, "blue: full light is white (%d tones)", tones);
        double prev = 1e9;
        bool ok = true;
        for (int i = 0; i <= 100; ++i) {
            const double t = blue_tone(i / 100.0, tones);
            const Vec3 c = blue_tone_color(i / 100.0, tones);
            ok = ok && t >= 0 && t <= kBlueToneMax + 1e-12 && t <= prev + 1e-12;
            // Each channel between the blue and white: lighter than the lines.
            ok = ok && c.x >= kNonPhotoBlue.x - 1e-12 && c.x <= 1 && c.y >= kNonPhotoBlue.y - 1e-12 && c.y <= 1 &&
                 c.z >= kNonPhotoBlue.z - 1e-12 && c.z <= 1;
            prev = t;
        }
        CHECK(ok, "blue tones stay between white and non-photo blue, lighter with more light (%d tones)", tones);
    }
    CHECK(near(blue_tone(0.0, 4), kBlueToneMax, 1e-12), "blue: darkest band reaches the max tint");
    CHECK(near3(kNonPhotoBlue * 255.0, {164, 221, 237}, 1e-9), "non-photo blue is #A4DDED");

    // Paper to pixels.
    const Paper& p12 = kPapers[kDefaultPaper];
    CHECK(p12.width_in == 12 && p12.height_in == 18 && kPrintDpis[kDefaultDpi] == 300, "default print size 12 x 18 at 300");
    const PrintPixels pp = print_pixels(p12, false, 300), pl = print_pixels(p12, true, 300);
    CHECK(pp.width == 3600 && pp.height == 5400 && pl.width == 5400 && pl.height == 3600, "12 x 18 in at 300 dpi");
    CHECK(near(paper_aspect(p12, false), 2.0 / 3, 1e-12) && near(paper_aspect(p12, true), 1.5, 1e-12), "paper aspect");
    for (const Paper& paper : kPapers) {
        CHECK(paper.width_in > 0 && paper.width_in <= paper.height_in, "paper %.*s is portrait", int(paper.name.size()),
              paper.name.data());
        for (int dpi : kPrintDpis) {
            const PrintPixels px = print_pixels(paper, false, dpi);
            CHECK(std::abs(px.width - paper.width_in * dpi) <= 0.5 && std::abs(px.height - paper.height_in * dpi) <= 0.5,
                  "paper %.*s at %d dpi", int(paper.name.size()), paper.name.data(), dpi);
        }
    }
    CHECK(print_pixels(p12, false, 0).width == 0 && print_pixels({"x", 0, 5}, false, 300).height == 0, "bad print size");

    // CRC-32 check values, and the IEND chunk's well-known CRC.
    CHECK(crc32("123456789") == 0xCBF43926u && crc32("") == 0 && crc32("IEND") == 0xAE426082u, "crc32");

    // pHYs: a minimal 1x1 PNG (signature, IHDR, IDAT, IEND).
    auto chunk = [](std::string_view type, std::string_view data) {
        std::string c;
        const auto put = [&](unsigned v) { for (int s = 24; s >= 0; s -= 8) c.push_back(char((v >> s) & 0xFF)); };
        put(unsigned(data.size()));
        const std::string body = std::string(type) + std::string(data);
        c += body;
        put(crc32(body));
        return c;
    };
    const std::string ihdr("\0\0\0\1\0\0\0\1\x08\x06\0\0\0", 13);
    const std::string idat("\x78\x9c\x63\x60\x00\x00\x00\x02\x00\x01", 10);
    const std::string png = std::string("\x89PNG\r\n\x1a\n", 8) + chunk("IHDR", ihdr) + chunk("IDAT", idat) + chunk("IEND", "");
    CHECK(png_dpi(png) == 0, "plain PNG has no DPI");
    const std::string p300 = png_with_dpi(png, 300);
    CHECK(png_dpi(p300) == 300 && p300.size() == png.size() + 21, "pHYs added at 300 dpi");
    CHECK(p300.substr(8 + 25 + 4, 4) == "pHYs", "pHYs right after IHDR");
    const std::string p600 = png_with_dpi(p300, 600);
    CHECK(png_dpi(p600) == 600 && p600.size() == p300.size(), "pHYs replaced, not doubled");
    // Every chunk's CRC still checks out.
    bool crcs = true;
    for (std::size_t at = 8; at + 12 <= p600.size();) {
        const auto b = [&](std::size_t i) { return unsigned(static_cast<unsigned char>(p600[i])); };
        const unsigned len = b(at) << 24 | b(at + 1) << 16 | b(at + 2) << 8 | b(at + 3);
        const std::size_t end = at + 8 + len;
        const unsigned crc = b(end) << 24 | b(end + 1) << 16 | b(end + 2) << 8 | b(end + 3);
        crcs = crcs && crc == crc32(std::string_view(p600).substr(at + 4, 4 + len));
        at = end + 4;
    }
    CHECK(crcs, "PNG chunk CRCs after setting the DPI");
    CHECK(png_with_dpi("not a png", 300) == "not a png" && png_with_dpi(png, 0) == png, "pHYs leaves non-PNGs alone");
}

static void check_aspects() {
    for (const FrameAspect& fa : kFrameAspects) {
        CHECK(aspect_ratio(fa.name) == fa.ratio, "aspect %s by name", std::string(fa.name).c_str());
        CHECK(aspect_name(fa.ratio) == fa.name, "aspect name %s", std::string(fa.name).c_str());
    }
    CHECK(near(aspect_ratio("1.50:1"), 1.5, 1e-12) && near(aspect_ratio("3:2"), 1.5, 1e-12) && near(aspect_ratio("2"), 2, 1e-12),
          "custom aspects");
    CHECK(aspect_ratio("Custom") == 0 && aspect_ratio("") == 0 && aspect_ratio("1:0") == 0 && aspect_ratio("x:1") == 0 &&
              aspect_ratio("2:1 ") == 0 && aspect_ratio("-1:1") == 0 && aspect_ratio("100:1") == 0,
          "bad aspects read as off");
    // Transfer grid: square cells, edges included, rows from the top.
    for (double a : {16.0 / 9, 2.39, 1.0, 0.75})
        for (int n : {2, 3, 4, 8, 12, 24, 40, kGridMax}) {
            const TransferGrid g = transfer_grid(n, a);
            bool ok = int(g.xs.size()) == n + 1 && g.xs.front() == 0 && g.xs.back() == 1 && g.ys.front() == 0 &&
                      g.ys.back() == 1;
            for (std::size_t i = 1; i < g.xs.size(); ++i) ok = ok && near((g.xs[i] - g.xs[i - 1]) * a, 1.0 / n * a, 1e-12);
            // Every full row is square: height in frame units * frame height == width of a column.
            for (std::size_t j = 1; j + 1 < g.ys.size(); ++j) ok = ok && near(g.ys[j] - g.ys[j - 1], a / n, 1e-12);
            ok = ok && g.ys[g.ys.size() - 1] - g.ys[g.ys.size() - 2] <= a / n + 1e-12;
            CHECK(ok, "transfer grid %d across at %.2f", n, a);
        }
    CHECK(transfer_grid(0, 1.5).xs.empty() && transfer_grid(4, 0).ys.empty(), "transfer grid off");
    CHECK(int(transfer_grid(500, 1.5).xs.size()) == kGridMax + 1, "custom transfer grid clamps to %d across", kGridMax);
    CHECK(aspect_name(1.5) == "1.50:1" && aspect_ratio(aspect_name(1.5)) == 1.5 && aspect_name(0) == "Off", "custom aspect names");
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
        CHECK(near(m.shoulder_width / H, 1.7, 0.2), "adult male: shoulder joints %.2f heads apart", m.shoulder_width / H);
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

    // M1: pose, forward kinematics, limits, IK, mirroring, files.
    for (Preset pr : {Preset::AdultMale, Preset::AdultFemale, Preset::Child6, Preset::Teen14, Preset::HeroMale, Preset::HeroFemale,
                      Preset::Elderly}) {
        const Skeleton s = build_rest_skeleton(preset(pr));
        const std::string label(preset_name(pr));
        check_fk(s, label.c_str());
        check_ik(s, label.c_str());
    }
    {
        const Skeleton s = build_rest_skeleton(preset(Preset::AdultMale));
        check_angles_and_limits(s);
        check_signs(s);
        check_mirror(s);
    }
    check_files();

    // M2: mesh for every preset and at slider extremes; camera.
    for (BodyStyle style : {BodyStyle::Wooden, BodyStyle::Anatomical}) {
        const std::string sn(body_style_name(style));
        for (Preset pr : {Preset::AdultMale, Preset::AdultFemale, Preset::Child6, Preset::Teen14, Preset::HeroMale,
                          Preset::HeroFemale, Preset::Elderly}) {
            BodyParams b = preset(pr);
            b.style = style;
            check_mesh(b, (sn + ", " + std::string(preset_name(pr))).c_str());
        }
        for (double mass : {0.0, 1.0})
            for (double build : {0.0, 1.0}) {
                BodyParams b; b.mass = mass; b.build = build; b.legs = 1.15; b.heads = 9.5; b.shoulders = 1.3; b.hips = 0.8;
                b.style = style;
                check_mesh(b, (sn + ", extreme sliders").c_str());
            }
    }
    check_anatomy();
    check_camera();

    // M3: picking, editing, undo, pose presets.
    check_picking();
    check_editing();
    check_history();
    check_pose_presets();

    // M4: storyboard camera.
    check_storyboard();

    // M5: lights and styles.
    check_lighting();

    // M6: files.
    check_aspects();

    // After 1.0: non-photo blue print style and print-size export.
    check_print();

    std::printf("selftest: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

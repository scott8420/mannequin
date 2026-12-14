#include "core/Mesh.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

namespace mannequin {
namespace {

constexpr int kAround = 24;  // vertices around each part
constexpr int kCapRows = 6;  // rows per end cap (capsules), per half (ellipsoids)

class Builder {
public:
    explicit Builder(Mesh& m) : m_(m) {}

    // A closed surface from a south pole (v = 0) to a north pole (v = 1),
    // `rows` interior rings, each kAround around. `at(ring, theta)` gives the
    // points; ring runs 0 .. rows + 1 with the poles at both ends.
    void surface(J joint, int rows, const Vec3& inside, const std::function<Vec3(int, double)>& at) {
        const auto base = static_cast<std::uint32_t>(m_.vertices.size());
        const auto first = static_cast<std::uint32_t>(m_.indices.size());
        auto add = [&](Vec3 p) {
            MeshVertex v;
            v.position = p;
            v.joint[0] = v.joint[1] = v.pick = static_cast<int>(joint);
            m_.vertices.push_back(v);
        };
        add(at(0, 0));
        for (int r = 1; r <= rows; ++r)
            for (int k = 0; k < kAround; ++k) add(at(r, 2 * kPi * k / kAround));
        add(at(rows + 1, 0));
        const std::uint32_t south = base, north = base + 1 + rows * kAround;
        auto ring = [&](int r, int k) { return base + 1 + (r - 1) * kAround + (k % kAround); };

        auto tri = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            // Wind so the face points away from a point inside the (convex) part.
            const Vec3 pa = m_.vertices[a].position, pb = m_.vertices[b].position, pc = m_.vertices[c].position;
            const Vec3 n = cross(pb - pa, pc - pa);
            if (dot(n, (pa + pb + pc) * (1.0 / 3) - inside) < 0) std::swap(b, c);
            m_.indices.insert(m_.indices.end(), {a, b, c});
        };
        for (int k = 0; k < kAround; ++k) tri(south, ring(1, k), ring(1, k + 1));
        for (int r = 1; r < rows; ++r)
            for (int k = 0; k < kAround; ++k) {
                tri(ring(r, k), ring(r + 1, k), ring(r + 1, k + 1));
                tri(ring(r, k), ring(r + 1, k + 1), ring(r, k + 1));
            }
        for (int k = 0; k < kAround; ++k) tri(north, ring(rows, k + 1), ring(rows, k));

        // Smooth normals within the part (area-weighted face normals).
        const auto end = static_cast<std::uint32_t>(m_.indices.size());
        for (std::uint32_t i = first; i < end; i += 3) {
            const std::uint32_t a = m_.indices[i], b = m_.indices[i + 1], c = m_.indices[i + 2];
            const Vec3 n = cross(m_.vertices[b].position - m_.vertices[a].position,
                                 m_.vertices[c].position - m_.vertices[a].position);
            for (std::uint32_t v : {a, b, c}) m_.vertices[v].normal = m_.vertices[v].normal + n;
        }
        for (std::uint32_t v = base; v < m_.vertices.size(); ++v) m_.vertices[v].normal = normalize(m_.vertices[v].normal);
        m_.parts.push_back({joint, joint, first, end - first, base,
                            static_cast<std::uint32_t>(m_.vertices.size()) - base});
    }

    // Ellipsoid with semi-axes along x, y, z of the given frame (vectors carry
    // the length). taper > 0 makes it an egg, broader toward +Y (a rib cage);
    // taper < 0 broader toward -Y.
    void ellipsoid(J joint, const Vec3& c, const Vec3& X, const Vec3& Y, const Vec3& Z, double taper = 0) {
        const int rows = 2 * kCapRows - 1;
        surface(joint, rows, c, [&](int r, double th) {
            const double phi = -kPi / 2 + kPi * r / (rows + 1);
            const double k = std::cos(phi) * (1 + taper * std::sin(phi));
            return c + Y * std::sin(phi) + (X * std::cos(th) + Z * std::sin(th)) * k;
        });
    }
    void sphere(J joint, const Vec3& c, double r) { ellipsoid(joint, c, {r, 0, 0}, {0, r, 0}, {0, 0, r}); }

    // Tapered capsule from a (radius ra) to b (radius rb). The cross-section is
    // squashed by `flat` along `side` (1 = round), for hands and torso parts.
    void capsule(J joint, const Vec3& a, const Vec3& b, double ra, double rb, const Vec3& side = {1, 0, 0},
                 double flat = 1.0) {
        const Vec3 u = normalize(b - a);
        Vec3 e1 = side - u * dot(side, u);
        if (length(e1) < 1e-6) e1 = std::fabs(u.x) < 0.9 ? Vec3{1, 0, 0} - u * u.x : Vec3{0, 0, 1} - u * u.z;
        e1 = normalize(e1);
        const Vec3 e2 = cross(u, e1);
        const int rows = 2 * kCapRows;
        surface(joint, rows, (a + b) * 0.5, [&](int r, double th) {
            const bool first_half = r <= kCapRows;
            const double phi = first_half ? -kPi / 2 + (kPi / 2) * r / kCapRows
                                          : (kPi / 2) * (r - kCapRows - 1) / kCapRows;
            const Vec3& o = first_half ? a : b;
            const double rad = first_half ? ra : rb;
            const Vec3 ringv = e1 * (flat * std::cos(th)) + e2 * std::sin(th);
            return o + u * (rad * std::sin(phi)) + ringv * (rad * std::cos(phi));
        });
    }

    // The part just built selects `j` when clicked.
    void picks(J j) {
        MeshPart& p = m_.parts.back();
        p.pick = j;
        for (std::uint32_t v = p.first_vertex; v < p.first_vertex + p.vertex_count; ++v)
            m_.vertices[v].pick = static_cast<int>(j);
    }

private:
    Mesh& m_;
};

}  // namespace

Mesh build_mannequin_mesh(const Skeleton& s, const BodyParams& b) {
    Mesh m;
    Builder B(m);
    const Landmarks& L = s.landmarks;
    auto P = [&](J j) { return s.rest_world(j); };

    const double S = L.crown;
    const double H = L.crown - L.chin;               // head height
    const double g = 0.85 + 0.4 * std::clamp(b.mass, 0.0, 1.0);  // girth
    const double fem = 1.0 - std::clamp(b.build, 0.0, 1.0);
    const double sw = L.shoulder_width;
    const double hipHalf = P(J::HipL).x;

    // ── Head, face, neck ──
    const Vec3 headC{0, L.chin + 0.5 * H, 0.03 * H};
    B.ellipsoid(J::Head, headC, {0.34 * H, 0, 0}, {0, 0.5 * H, 0}, {0, 0, 0.42 * H});
    // A brow-and-nose ridge so the figure's facing reads at a glance.
    B.ellipsoid(J::Head, {0, L.chin + 0.42 * H, 0.40 * H}, {0.07 * H, 0, 0}, {0, 0.16 * H, 0}, {0, 0, 0.07 * H});
    const double neckR = 0.03 * S * g * (0.92 + 0.08 * b.build);
    B.capsule(J::Neck, P(J::Neck), P(J::Head), neckR, neckR * 0.9);

    // ── Torso: rib cage (an egg, broad at the shoulders), abdomen, pelvis ──
    const double chestY = P(J::Chest).y, shoulderY = L.shoulder, abdY = P(J::Abdomen).y;
    const double ribHalfW = 0.5 * sw * (0.80 - 0.05 * fem) * std::sqrt(g);
    const double ribTop = shoulderY + 0.03 * S, ribBot = abdY + 0.25 * (chestY - abdY);
    B.ellipsoid(J::Chest, {0, 0.5 * (ribTop + ribBot), 0.005 * S},
                {ribHalfW, 0, 0}, {0, 0.5 * (ribTop - ribBot), 0}, {0, 0, ribHalfW * 0.58 * g}, 0.28);
    const double pelvisHalfW = (hipHalf + 0.05 * S * g) * (0.97 + 0.08 * fem);
    const double waistHalfW = std::max(ribHalfW * (0.70 - 0.08 * fem), pelvisHalfW * 0.85);
    B.ellipsoid(J::Abdomen, {0, abdY + 0.35 * (chestY - abdY), 0},
                {waistHalfW, 0, 0}, {0, 0.55 * (chestY - abdY), 0}, {0, 0, waistHalfW * 0.68 * g});
    const double pelvisTop = abdY + 0.02 * S, pelvisBot = L.hip - 0.065 * S;
    B.ellipsoid(J::Pelvis, {0, 0.5 * (pelvisTop + pelvisBot), -0.005 * S},
                {pelvisHalfW, 0, 0}, {0, 0.5 * (pelvisTop - pelvisBot), 0}, {0, 0, pelvisHalfW * 0.70}, -0.18);

    // ── Limbs, both sides (built from each side's own joints, so they mirror exactly) ──
    const double upper = L.shoulder - L.elbow, fore = L.elbow - L.wrist, hand = L.wrist - L.fingertip;
    const double thigh = L.hip - L.knee, shin = L.knee - L.ankle, foot = L.foot_length;
    const double armK = g * (0.9 + 0.15 * b.build);
    const double legK = g * (0.95 + 0.08 * fem);

    for (int side : {+1, -1}) {
        const bool left = side > 0;
        auto pick = [&](J l, J r) { return left ? l : r; };
        const J clav = pick(J::ClavicleL, J::ClavicleR), shoulder = pick(J::ShoulderL, J::ShoulderR),
                elbow = pick(J::ElbowL, J::ElbowR), wrist = pick(J::WristL, J::WristR),
                thumb = pick(J::ThumbL, J::ThumbR), hip = pick(J::HipL, J::HipR), knee = pick(J::KneeL, J::KneeR),
                ankle = pick(J::AnkleL, J::AnkleR), toe = pick(J::ToeL, J::ToeR);
        const Vec3 sh = P(shoulder), el = P(elbow), wr = P(wrist), hp = P(hip), kn = P(knee), an = P(ankle), to = P(toe);

        // Arm: shoulder ball (rides on the clavicle), upper arm, elbow ball, forearm, wrist ball, mitten.
        const double rUpper = 0.17 * upper * armK, rElbow = 0.12 * upper * armK;
        const double rFore = 0.15 * fore * armK, rWrist = 0.10 * fore * armK;
        B.sphere(clav, sh, rUpper * 1.12);
        B.picks(shoulder);
        B.capsule(shoulder, sh + (el - sh) * 0.12, el - (el - sh) * 0.08, rUpper, rElbow);
        B.sphere(elbow, el, rElbow * 1.05);
        B.capsule(elbow, el + (wr - el) * 0.08, wr - (wr - el) * 0.06, rFore, rWrist);
        B.sphere(wrist, wr, rWrist * 1.0);
        // Mitten: palm in, so thin across x, broad front to back.
        const Vec3 handTop = wr + Vec3{0, -0.12 * hand, 0}, handTip = wr + Vec3{0, -0.92 * hand, 0};
        B.capsule(wrist, handTop, handTip, 0.21 * hand * armK, 0.17 * hand, {1, 0, 0}, 0.45);
        const Vec3 th = P(thumb);
        B.capsule(thumb, th, th + Vec3{-side * 0.04 * hand, -0.28 * hand, 0.10 * hand}, 0.075 * hand, 0.06 * hand);

        // Leg: hip ball, thigh, knee ball, shin, ankle ball, foot, toes.
        const double rThigh = 0.20 * thigh * legK, rKnee = 0.115 * thigh * legK;
        const double rShin = 0.14 * shin * legK, rAnkle = 0.075 * shin * legK;
        B.sphere(hip, hp, rThigh * 0.95);
        B.capsule(hip, hp + (kn - hp) * 0.10, kn - (kn - hp) * 0.06, rThigh, rKnee);
        B.sphere(knee, kn, rKnee * 1.08);
        B.capsule(knee, kn + (an - kn) * 0.08, an - (an - kn) * 0.04, rShin, rAnkle);
        B.sphere(ankle, an, rAnkle * 1.1);
        // Foot from heel to ball, resting on the floor; toes from the ball forward.
        const double footTopY = an.y;
        const double heelZ = -0.15 * foot, ballZ = to.z;
        B.ellipsoid(ankle, {an.x, 0.5 * footTopY, 0.5 * (heelZ + ballZ)},
                    {0.17 * foot * legK, 0, 0}, {0, 0.5 * footTopY, 0}, {0, 0, 0.5 * (ballZ - heelZ) + 0.02 * foot});
        const double toeLen = 0.85 * foot - ballZ;
        B.ellipsoid(toe, {to.x, to.y, ballZ + 0.5 * toeLen}, {0.15 * foot * legK, 0, 0}, {0, to.y, 0},
                    {0, 0, 0.5 * toeLen + 0.02 * foot});
    }
    return m;
}

}  // namespace mannequin

#include "core/Mesh.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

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

    // A lofted part: horizontal cross-sections stacked bottom to top, each a
    // superellipse (exponent n: 2 = ellipse, larger = boxier) with half-width w
    // and its own front (+z) and back (-z) extents. Control rows are smoothed
    // with Catmull-Rom; the first and last rows are the poles (w unused).
    struct Row { double y, w, front, back; };
    void loft(J joint, const std::vector<Row>& ctl, double n, int samples = 18) {
        auto cr = [](double p0, double p1, double p2, double p3, double t) {
            return 0.5 * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t +
                          (3 * p1 - p0 - 3 * p2 + p3) * t * t * t);
        };
        // Interior rows only (skip the poles), resampled evenly along the control index.
        const int last = static_cast<int>(ctl.size()) - 1;
        std::vector<Row> rows;
        for (int i = 0; i < samples; ++i) {
            const double u = 1 + (last - 2) * double(i) / (samples - 1);  // 1 .. last-1
            const int k = std::min(static_cast<int>(u), last - 2);
            const double t = u - k;
            const Row &a = ctl[std::max(k - 1, 1)], &b = ctl[k], &c = ctl[k + 1], &d = ctl[std::min(k + 2, last - 1)];
            Row r{cr(a.y, b.y, c.y, d.y, t), cr(a.w, b.w, c.w, d.w, t), cr(a.front, b.front, c.front, d.front, t),
                  cr(a.back, b.back, c.back, d.back, t)};
            rows.push_back(r);
        }
        auto sp = [n](double v) { return std::copysign(std::pow(std::fabs(v), 2.0 / n), v); };
        const Row &south = ctl.front(), &north = ctl.back();
        Vec3 inside{0, 0, 0};
        for (const Row& r : rows) inside = inside + Vec3{0, r.y, 0.5 * (r.front + r.back)} * (1.0 / rows.size());
        const int nrows = static_cast<int>(rows.size());
        surface(joint, nrows, inside, [&](int r, double th) -> Vec3 {
            if (r == 0) return {0, south.y, 0.5 * (south.front + south.back)};
            if (r == nrows + 1) return {0, north.y, 0.5 * (north.front + north.back)};
            const Row& q = rows[r - 1];
            const double zc = 0.5 * (q.front + q.back), dz = 0.5 * (q.front - q.back);
            const double c = std::cos(th), s = std::sin(th);
            return {q.w * sp(std::fabs(c) < 1e-12 ? 0.0 : c), q.y, zc + dz * sp(std::fabs(s) < 1e-12 ? 0.0 : s)};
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

    // ── Head, neck ──
    // A carved egg like a wooden mannequin's: a full cranium that sweeps back,
    // a narrower jaw and a small chin, and a nose ridge so the facing reads.
    {
        // y in heads above the chin; half-width, front and back z in heads.
        static constexpr double kHead[][4] = {
            {0.00, 0.00, 0.24, 0.24},   // under the chin (pole)
            {0.03, 0.11, 0.33, 0.08},
            {0.10, 0.19, 0.38, -0.10},  // jaw line runs back and up toward the ear
            {0.22, 0.25, 0.41, -0.25},
            {0.38, 0.30, 0.43, -0.35},
            {0.55, 0.325, 0.43, -0.40},
            {0.70, 0.33, 0.41, -0.42},
            {0.83, 0.30, 0.34, -0.39},
            {0.92, 0.24, 0.24, -0.31},
            {0.975, 0.14, 0.12, -0.18},
            {1.00, 0.00, -0.03, -0.03},  // crown (pole)
        };
        std::vector<Builder::Row> rows;
        for (const auto& r : kHead) rows.push_back({L.chin + r[0] * H, r[1] * H, r[2] * H, r[3] * H});
        B.loft(J::Head, rows, 2.2, 20);
        B.ellipsoid(J::Head, {0, L.chin + 0.36 * H, 0.40 * H}, {0.05 * H, 0, 0}, {0, 0.12 * H, 0}, {0, 0, 0.065 * H});
    }
    const double neckR = 0.03 * S * g * (0.92 + 0.08 * b.build);
    B.capsule(J::Neck, P(J::Neck), P(J::Head), neckR, neckR * 0.9);

    // ── Torso: abdomen and pelvis here; the rib cage block after the limb sizes ──
    const double chestY = P(J::Chest).y, shoulderY = L.shoulder, abdY = P(J::Abdomen).y;
    const double ribHalfW = 0.5 * sw * (0.80 - 0.05 * fem) * std::sqrt(g);
    const double ribBot = abdY + 0.25 * (chestY - abdY);
    const double pelvisHalfW = (hipHalf + 0.05 * S * g) * (0.97 + 0.08 * fem);
    // The waist tucks inside the rib cage's lower rim, whatever the hips do.
    const double waistHalfW = std::min(std::max(ribHalfW * (0.70 - 0.08 * fem), pelvisHalfW * 0.85),
                                       0.85 * std::min(ribHalfW, 0.70 * P(J::ShoulderL).x));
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

    // Rib cage: a carved block, broad and square across the shoulders, with
    // the shoulder balls seated in sockets at its upper corners (as on a
    // wooden mannequin), narrowing to the waist and rounding over to the neck.
    {
        const Vec3 sh = P(J::ShoulderL);
        const double rBall = 0.17 * upper * armK * 1.15;
        const double wSh = sh.x - 0.22 * rBall;           // flank at shoulder height: the ball half sinks in
        const double D = std::max(ribHalfW * 0.58 * g, 0.8 * rBall);  // half-depth
        const double bot = ribBot, top = shoulderY + 0.03 * S;
        auto Y = [&](double t) { return bot + (top - bot) * t; };
        const double tSh = (sh.y - bot) / (top - bot);
        const double wLo = std::min(ribHalfW, wSh * 0.74);
        const std::vector<Builder::Row> rows = {
            {Y(0.00), 0, 0.60 * D, -0.60 * D},
            {Y(0.04), 0.80 * wLo, 0.80 * D, -0.80 * D},
            {Y(0.20), 0.95 * wLo, 0.98 * D, -0.92 * D},
            {Y(0.45), 1.00 * wLo, 1.05 * D, -0.98 * D},
            {Y(tSh - 0.22), 0.4 * wLo + 0.6 * wSh, 1.00 * D, -1.00 * D},
            {Y(tSh - 0.05), wSh, 0.92 * D, -0.95 * D},
            {Y(tSh + 0.08), 0.92 * wSh, 0.80 * D, -0.86 * D},
            {Y(0.97), 0.55 * wSh, 0.50 * D, -0.58 * D},
            {Y(1.00), 0, 0.00 * D, -0.05 * D},
        };
        B.loft(J::Chest, rows, 2.8, 22);
    }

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
        // Shoulder ball, seated in the chest block's socket.
        const double rBall = rUpper * 1.15;
        B.sphere(clav, sh, rBall);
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

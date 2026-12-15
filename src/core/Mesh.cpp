#include "core/Mesh.hpp"

#include <algorithm>
#include <array>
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
    void surface(J joint, int rows, const Vec3& inside, const std::function<Vec3(int, double)>& at, int around = kAround) {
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
            for (int k = 0; k < around; ++k) add(at(r, 2 * kPi * k / around));
        add(at(rows + 1, 0));
        const std::uint32_t south = base, north = base + 1 + rows * around;
        auto ring = [&](int r, int k) { return base + 1 + (r - 1) * around + (k % around); };

        // Wound consistently by the grid; the whole part flips afterwards if it
        // came out inside out. (A part needn't be convex: a slanted cut, a hollow.)
        (void)inside;
        auto tri = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) { m_.indices.insert(m_.indices.end(), {a, b, c}); };
        for (int k = 0; k < around; ++k) tri(south, ring(1, k), ring(1, k + 1));
        for (int r = 1; r < rows; ++r)
            for (int k = 0; k < around; ++k) {
                tri(ring(r, k), ring(r + 1, k), ring(r + 1, k + 1));
                tri(ring(r, k), ring(r + 1, k + 1), ring(r, k + 1));
            }
        for (int k = 0; k < around; ++k) tri(north, ring(rows, k + 1), ring(rows, k));
        {
            double vol = 0;
            for (std::size_t i = first; i < m_.indices.size(); i += 3)
                vol += dot(m_.vertices[m_.indices[i]].position,
                           cross(m_.vertices[m_.indices[i + 1]].position, m_.vertices[m_.indices[i + 2]].position));
            if (vol < 0)
                for (std::size_t i = first; i < m_.indices.size(); i += 3) std::swap(m_.indices[i + 1], m_.indices[i + 2]);
        }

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
    // A muscle or a hollow: the surface swells (amount > 0) or sinks (< 0) by
    // that fraction of its distance from the row's centre, falling off as a
    // Gaussian over sy (along the rows) and sth (radians around). Angles: 0 is
    // +X, pi/2 the front (+Zd), -pi/2 the back.
    // `sharp` above 2 flattens the top and steepens the edge: a defined
    // muscle rather than a soft swell.
    struct Blob { double y, th, sy, sth, amount, sharp = 2; };
    // By default rows stack up y with front toward +z; origin/U/X/Zd put the
    // loft in any frame (U along the rows, X across, Zd front).
    void loft(J joint, const std::vector<Row>& ctl, double n, int samples = 18, const Vec3& origin = {},
              const Vec3& U = {0, 1, 0}, const Vec3& X = {1, 0, 0}, const Vec3& Zd = {0, 0, 1},
              const std::vector<Blob>& blobs = {}, int around = kAround,
              const std::function<void(double& x, double& y, double& z)>& warp = {}) {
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
            // y runs linearly so rows never fold back on unevenly spaced controls.
            Row r{b.y + (c.y - b.y) * t, cr(a.w, b.w, c.w, d.w, t), cr(a.front, b.front, c.front, d.front, t),
                  cr(a.back, b.back, c.back, d.back, t)};
            rows.push_back(r);
        }
        auto sp = [n](double v) { return std::copysign(std::pow(std::fabs(v), 2.0 / n), v); };
        const Row &south = ctl.front(), &north = ctl.back();
        auto at = [&](double x, double y, double z) {
            if (warp) warp(x, y, z);   // a cut that isn't square to the part, say
            return origin + U * y + X * x + Zd * z;
        };
        Vec3 inside = origin;
        for (const Row& r : rows) inside = inside + (at(0, r.y, 0.5 * (r.front + r.back)) - origin) * (1.0 / rows.size());
        const int nrows = static_cast<int>(rows.size());
        surface(joint, nrows, inside, [&](int r, double th) -> Vec3 {
            if (r == 0) return at(0, south.y, 0.5 * (south.front + south.back));
            if (r == nrows + 1) return at(0, north.y, 0.5 * (north.front + north.back));
            const Row& q = rows[r - 1];
            const double zc = 0.5 * (q.front + q.back), dz = 0.5 * (q.front - q.back);
            const double c = std::cos(th), s = std::sin(th);
            double k = 1;
            for (const Blob& b : blobs) {
                double d = std::remainder(th - b.th, 2 * kPi);
                const double e = (q.y - b.y) / b.sy, f = d / b.sth;
                const double q = e * e + f * f;
                k += b.amount * std::exp(-0.5 * (b.sharp == 2 ? q : std::pow(q, 0.5 * b.sharp)));
            }
            return at(k * q.w * sp(std::fabs(c) < 1e-12 ? 0.0 : c), q.y, zc + k * dz * sp(std::fabs(s) < 1e-12 ? 0.0 : s));
        }, around);
    }

    // A turned limb segment: a tapered cylinder from a (radius ra) to b (rb)
    // with flat, softly rounded ends, as on a wooden mannequin. `flat` squashes
    // the section along `side`.
    void limb(J joint, const Vec3& a, const Vec3& b, double ra, double rb, const Vec3& side = {1, 0, 0},
              double flat = 1.0) {
        const Vec3 u = normalize(b - a);
        Vec3 e1 = side - u * dot(side, u);
        if (length(e1) < 1e-6) e1 = std::fabs(u.x) < 0.9 ? Vec3{1, 0, 0} - u * u.x : Vec3{0, 0, 1} - u * u.z;
        e1 = normalize(e1);
        const Vec3 e2 = cross(e1, u);
        const double len = length(b - a), ea = 0.30 * ra, eb = 0.30 * rb;
        auto row = [&](double t, double r) { return Row{t, r * flat, r, -r}; };
        const std::vector<Row> rows = {
            row(0, 0), row(0.10 * ea, 0.62 * ra), row(0.45 * ea, 0.90 * ra), row(ea, ra),
            row(0.5 * len, 0.5 * (ra + rb)),
            row(len - eb, rb), row(len - 0.45 * eb, 0.90 * rb), row(len - 0.10 * eb, 0.62 * rb), row(len, 0),
        };
        loft(joint, rows, 2.0, 16, a, u, e1, e2);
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

Mesh build_anatomical_mesh(const Skeleton& s, const BodyParams& b);
Mesh build_wooden_mesh(const Skeleton& s, const BodyParams& b);

}  // namespace

Mesh build_mannequin_mesh(const Skeleton& s, const BodyParams& b) {
    return b.style == BodyStyle::Anatomical ? build_anatomical_mesh(s, b) : build_wooden_mesh(s, b);
}

namespace {

Mesh build_wooden_mesh(const Skeleton& s, const BodyParams& b) {
    // Modelled on the classic wooden artist's mannequin: an egg head, a tapered
    // chest block with the shoulder caps set flush in its sides, a waist block,
    // a pelvis block, turned limbs with small ball joints between flat ends,
    // paddle hands and wedge feet.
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

    const double upper = L.shoulder - L.elbow, fore = L.elbow - L.wrist, hand = L.wrist - L.fingertip;
    const double thigh = L.hip - L.knee, shin = L.knee - L.ankle, foot = L.foot_length;
    const double armK = g * (0.9 + 0.15 * b.build);
    const double legK = g * (0.95 + 0.08 * fem);
    const double rUpper = 0.16 * upper * armK, rElbow = 0.11 * upper * armK;
    const double rFore = 0.14 * fore * armK, rWrist = 0.095 * fore * armK;
    const double rThigh = 0.21 * thigh * legK, rKnee = 0.12 * thigh * legK;
    const double rShin = 0.15 * shin * legK, rAnkle = 0.08 * shin * legK;

    // ── Head: a smooth egg, fuller at the back of the skull, narrow at the chin ──
    {
        // y in heads above the chin; half-width, front and back z in heads.
        static constexpr double kHead[][4] = {
            {0.00, 0.00, 0.20, 0.20},   // under the chin (pole)
            {0.03, 0.12, 0.30, 0.04},
            {0.12, 0.20, 0.36, -0.12},
            {0.28, 0.265, 0.40, -0.26},
            {0.46, 0.305, 0.42, -0.35},
            {0.64, 0.32, 0.41, -0.40},
            {0.80, 0.30, 0.35, -0.39},
            {0.91, 0.24, 0.25, -0.31},
            {0.975, 0.14, 0.12, -0.18},
            {1.00, 0.00, -0.03, -0.03},  // crown (pole)
        };
        std::vector<Builder::Row> rows;
        for (const auto& r : kHead) rows.push_back({L.chin + r[0] * H, r[1] * H, r[2] * H, r[3] * H});
        B.loft(J::Head, rows, 2.1, 20);
    }
    const double neckR = 0.027 * S * g * (0.92 + 0.08 * b.build);
    B.limb(J::Neck, P(J::Neck) + Vec3{0, -0.02 * S, 0}, P(J::Head) + Vec3{0, 0.25 * H, -0.02 * H}, neckR, neckR * 0.9);

    // ── Chest block: broad and squared at the shoulders, tapering to the waist.
    // The shoulder caps sit in its upper corners, their outer faces about flush
    // with its sides. ──
    const double chestY = P(J::Chest).y, shoulderY = L.shoulder, abdY = P(J::Abdomen).y;
    const double ribHalfW = 0.5 * sw * (0.80 - 0.05 * fem) * std::sqrt(g);
    const Vec3 shL = P(J::ShoulderL);
    const double rCap = rUpper * 1.02;
    const double wSh = shL.x - 0.62 * rCap;            // the cap stands out about a third of its width
    const double wLo = std::min(ribHalfW * 0.92, wSh * 0.68);
    const double D = std::max(ribHalfW * 0.56 * g, 0.9 * rCap);  // chest half-depth
    const double ribBot = abdY + 0.30 * (chestY - abdY);
    {
        const double bot = ribBot, top = shoulderY + 0.03 * S;
        auto Y = [&](double t) { return bot + (top - bot) * t; };
        const double tSh = (shL.y - bot) / (top - bot);
        const std::vector<Builder::Row> rows = {
            {Y(0.00), 0, 0.55 * D, -0.55 * D},
            {Y(0.03), 0.85 * wLo, 0.80 * D, -0.80 * D},
            {Y(0.12), 1.00 * wLo, 0.92 * D, -0.88 * D},
            {Y(0.50), 0.45 * wLo + 0.55 * wSh, 1.05 * D, -0.97 * D},
            {Y(tSh - 0.08), wSh, 1.00 * D, -0.98 * D},
            {Y(tSh + 0.10), 0.96 * wSh, 0.84 * D, -0.88 * D},
            {Y(0.97), 0.68 * wSh, 0.50 * D, -0.58 * D},
            {Y(1.00), 0, 0.00 * D, -0.05 * D},
        };
        B.loft(J::Chest, rows, 2.6, 22);
    }

    // ── Waist block and pelvis block ──
    const double pelvisHalfW = (hipHalf + 0.62 * rThigh) * (0.98 + 0.08 * fem);
    const double waistHalfW = std::min(0.80 * wLo, std::max(0.62 * wLo, 0.70 * pelvisHalfW));
    const double pelvisTop = abdY - 0.005 * S;
    {
        const double bot = pelvisTop - 0.01 * S, top = ribBot + 0.015 * S;
        const double w = waistHalfW, d = w * 0.72 * g;
        const std::vector<Builder::Row> rows = {
            {bot, 0, 0.5 * d, -0.5 * d},
            {bot + 0.004 * S, 0.88 * w, 0.88 * d, -0.88 * d},
            {bot + 0.012 * S, w, d, -d},
            {0.5 * (bot + top), 1.04 * w, 1.04 * d, -1.02 * d},
            {top - 0.012 * S, w, d, -d},
            {top - 0.004 * S, 0.88 * w, 0.88 * d, -0.88 * d},
            {top, 0, 0.5 * d, -0.5 * d},
        };
        B.loft(J::Abdomen, rows, 2.4, 12);
    }
    {
        const double top = pelvisTop, hipY = L.hip, crotch = L.hip - 0.055 * S;
        const double w = pelvisHalfW, d = w * 0.62 * g;
        const std::vector<Builder::Row> rows = {
            {crotch, 0, 0.30 * d, -0.30 * d},
            {crotch + 0.004 * S, 0.30 * w, 0.62 * d, -0.62 * d},
            {crotch + 0.020 * S, 0.70 * w, 0.85 * d, -0.92 * d},
            {hipY, 0.97 * w, 0.95 * d, -1.05 * d},
            {hipY + 0.45 * (top - hipY), w, 1.00 * d, -1.00 * d},
            {top - 0.010 * S, 0.92 * w * (0.92 + 0.08 * fem), 0.92 * d, -0.92 * d},
            {top - 0.002 * S, 0.80 * w * (0.92 + 0.08 * fem), 0.78 * d, -0.78 * d},
            {top, 0, 0.40 * d, -0.40 * d},
        };
        B.loft(J::Pelvis, rows, 2.6, 18);
    }

    // ── Limbs, both sides (built from each side's own joints, so they mirror exactly) ──
    // A ball sits between two flat limb ends; the gap shows a band of it.
    auto ball = [](double end_r) { return 0.82 * end_r; };
    auto gap = [](double ball_r) { return 0.62 * ball_r; };
    for (int side : {+1, -1}) {
        const bool left = side > 0;
        auto pick = [&](J l, J r) { return left ? l : r; };
        const J clav = pick(J::ClavicleL, J::ClavicleR), shoulder = pick(J::ShoulderL, J::ShoulderR),
                elbow = pick(J::ElbowL, J::ElbowR), wrist = pick(J::WristL, J::WristR),
                hip = pick(J::HipL, J::HipR), knee = pick(J::KneeL, J::KneeR),
                ankle = pick(J::AnkleL, J::AnkleR), toe = pick(J::ToeL, J::ToeR);
        const Vec3 sh = P(shoulder), el = P(elbow), wr = P(wrist), hp = P(hip), kn = P(knee), an = P(ankle), to = P(toe);
        auto toward = [](const Vec3& a, const Vec3& b, double d) { return a + normalize(b - a) * d; };

        // Arm: shoulder cap (rides on the clavicle, selects the shoulder), upper
        // arm, elbow ball, forearm, wrist ball, paddle hand.
        B.sphere(clav, sh, rCap);
        B.picks(shoulder);
        const double bE = ball(rElbow), bW = ball(rWrist);
        B.limb(shoulder, toward(sh, el, 0.35 * rCap), toward(el, sh, gap(bE)), rUpper, rElbow);
        B.sphere(elbow, el, bE);
        B.limb(elbow, toward(el, wr, gap(bE)), toward(wr, el, gap(bW)), rFore, rWrist);
        B.sphere(wrist, wr, bW);
        // Paddle hand: one flat piece, palm facing in (thin across x).
        {
            const double h = hand;
            const std::vector<Builder::Row> rows = {
                {0.06 * h, 0, 0.05 * h, -0.05 * h},
                {0.10 * h, 0.055 * h, 0.13 * h, -0.13 * h},
                {0.30 * h, 0.075 * h, 0.22 * h, -0.20 * h},
                {0.58 * h, 0.075 * h, 0.24 * h, -0.21 * h},
                {0.82 * h, 0.060 * h, 0.19 * h, -0.17 * h},
                {0.95 * h, 0.035 * h, 0.10 * h, -0.09 * h},
                {1.00 * h, 0, 0.01 * h, -0.01 * h},
            };
            B.loft(wrist, rows, 2.0, 14, Vec3{wr.x, wr.y, wr.z}, {0, -1, 0}, {1, 0, 0}, {0, 0, 1});
        }

        // Leg: hip ball (sunk in the pelvis), thigh, knee ball, shin, ankle ball, wedge foot.
        const double bK = ball(rKnee), bA = ball(rAnkle) * 1.1;
        B.sphere(hip, hp, rThigh * 0.85);
        B.limb(hip, toward(hp, kn, 0.30 * rThigh), toward(kn, hp, gap(bK)), rThigh, rKnee);
        B.sphere(knee, kn, bK);
        B.limb(knee, toward(kn, an, gap(bK)), toward(an, kn, gap(bA) * 1.3), rShin, rAnkle);
        B.sphere(ankle, an, bA);
        // Wedge foot: flat sole on the floor, the top sloping from the ankle down
        // to a rounded toe. Rows run heel to toe (U = +z); front = top, back = sole.
        {
            const double f = foot, a = an.y, ballZ = to.z;
            const Vec3 o{an.x, 0, 0};
            const std::vector<Builder::Row> heel = {
                {-0.15 * f, 0, 0.45 * a, 0.25 * a},
                {-0.135 * f, 0.08 * f * legK, 0.85 * a, 0.0},
                {-0.08 * f, 0.105 * f * legK, 1.05 * a, 0.0},
                {0.10 * f, 0.13 * f * legK, 0.95 * a, 0.0},
                {ballZ - 0.03 * f, 0.15 * f * legK, 0.62 * a, 0.0},
                {ballZ, 0.15 * f * legK, 0.55 * a, 0.0},
                {ballZ + 0.004 * f, 0, 0.35 * a, 0.1 * a},
            };
            B.loft(ankle, heel, 3.0, 16, o, {0, 0, 1}, {1, 0, 0}, {0, 1, 0});
            const double T = 0.85 * f;  // toe tip
            auto Z = [&](double k) { return ballZ + (T - ballZ) * k; };
            const std::vector<Builder::Row> tip = {
                {ballZ - 0.004 * f, 0, 0.35 * a, 0.1 * a},
                {Z(0.00), 0.145 * f * legK, 0.54 * a, 0.0},
                {Z(0.40), 0.13 * f * legK, 0.42 * a, 0.0},
                {Z(0.78), 0.10 * f * legK, 0.30 * a, 0.0},
                {Z(0.94), 0.06 * f * legK, 0.20 * a, 0.0},
                {T, 0, 0.11 * a, 0.05 * a},
            };
            B.loft(toe, tip, 3.0, 12, o, {0, 0, 1}, {1, 0, 0}, {0, 1, 0});
        }
    }
    return m;
}

// ── The action figure ───────────────────────────────────────────────────────
// Modelled on the grey jointed figures artists pose: a faceless head with
// brow, cheek and jaw planes; a chest with collarbones, trapezius, pectorals
// (breasts on a feminine build) and shoulder balls set in its corners; an
// abdomen with the abdominal muscles; a short pelvis with glutes; limbs with
// defined muscles, cut at the joints like the figure's own parts; hands with
// finger blocks and a thumb; shoe-like feet. Masculine and feminine forms
// blend with `build`. Every part stays rigid on one joint.
Mesh build_anatomical_mesh(const Skeleton& s, const BodyParams& b) {
    Mesh m;
    Builder B(m);
    const Landmarks& L = s.landmarks;
    auto P = [&](J j) { return s.rest_world(j); };
    using Row = Builder::Row;
    using Blob = Builder::Blob;
    constexpr double kFront = kPi / 2, kBack = -kPi / 2;

    const double S = L.crown;
    const double H = L.crown - L.chin;
    const double g = 0.85 + 0.4 * std::clamp(b.mass, 0.0, 1.0);
    const double masc = std::clamp(b.build, 0.0, 1.0), fem = 1.0 - masc;
    const double tone = 0.55 + 0.45 * masc;   // how strongly the muscles show
    const double sw = L.shoulder_width;
    const double hipHalf = P(J::HipL).x;
    const double upper = L.shoulder - L.elbow, fore = L.elbow - L.wrist, hand = L.wrist - L.fingertip;
    const double thigh = L.hip - L.knee, shin = L.knee - L.ankle, foot = L.foot_length;
    const double armK = g * (0.82 + 0.20 * masc);
    const double legK = g * (0.94 + 0.05 * fem);
    const double rUpper = 0.168 * upper * armK, rElbow = 0.088 * upper * armK;
    const double rFore = 0.165 * fore * armK, rWrist = 0.080 * fore * armK;
    const double rThigh = 0.205 * thigh * legK * (1 - 0.08 * fem), rKnee = 0.140 * thigh * legK;
    const double rShin = 0.160 * shin * legK * (1 - 0.08 * fem), rAnkle = 0.056 * shin * legK * (1 - 0.10 * fem);

    // A part between two points: rows given as (t along a..c, lateral half
    // width, front, back) in metres; X is the side away from the body's centre
    // line (`out`), Zd the figure's front. Blob y and sy are in t.
    using Warp = std::function<void(double&, double&, double&)>;
    auto part = [&](J joint, const Vec3& a, const Vec3& c, const Vec3& out, const std::vector<std::array<double, 4>>& prof,
                    const std::vector<Blob>& blobs, double n, int samples, int around, const Warp& warp = {}) {
        const Vec3 U = normalize(c - a);
        Vec3 X = normalize(out - U * dot(out, U));
        Vec3 Z = Vec3{0, 0, 1} - U * U.z - X * X.z;
        if (length(Z) < 1e-6) Z = cross(X, U);
        Z = normalize(Z);
        const double len = length(c - a);
        std::vector<Row> rows;
        for (const auto& r : prof) rows.push_back({r[0] * len, r[1], r[2], r[3]});
        std::vector<Blob> bl;
        for (Blob x : blobs) {
            x.y *= len;
            x.sy *= len;
            bl.push_back(x);
        }
        B.loft(joint, rows, n, samples, a, U, X, Z, bl, around, warp);
    };
    // A round section through (t, r) points, with a bevelled cap at each end
    // so the cut between parts reads as a groove.
    auto round_prof = [](const std::vector<std::pair<double, double>>& pts, double flat = 1.0, double cap = 1.0) {
        std::vector<std::array<double, 4>> out;
        const auto& f = pts.front();
        const auto& l = pts.back();
        auto ring = [&](double t, double r) { out.push_back({t, r * flat, r, -r}); };
        out.push_back({f.first - 0.04 * cap, 0, 0, 0});
        ring(f.first - 0.032 * cap, 0.62 * f.second);
        ring(f.first - 0.016 * cap, 0.90 * f.second);
        for (const auto& [t, r] : pts) ring(t, r);
        ring(l.first + 0.016, 0.90 * l.second);
        ring(l.first + 0.032, 0.62 * l.second);
        out.push_back({l.first + 0.04, 0, 0, 0});
        return out;
    };
    // A muscle (sharp-edged swell) and a groove (narrow hollow).
    auto muscle = [](double y, double th, double sy, double sth, double amount) { return Blob{y, th, sy, sth, amount, 3.2}; };
    auto groove = [](double y, double th, double sy, double sth, double depth) { return Blob{y, th, sy, sth, -depth, 2}; };

    // ── Head: brow, cheekbones and a squared jaw over an egg; no face. ──
    {
        static constexpr double kHead[][4] = {
            {0.00, 0.00, 0.26, 0.20},
            {0.03, 0.11, 0.34, 0.06},
            {0.10, 0.19, 0.37, -0.06},
            {0.22, 0.25, 0.39, -0.24},
            {0.38, 0.30, 0.41, -0.38},
            {0.55, 0.335, 0.415, -0.46},
            {0.71, 0.335, 0.37, -0.47},
            {0.85, 0.29, 0.28, -0.40},
            {0.95, 0.18, 0.15, -0.25},
            {1.00, 0.00, -0.05, -0.05},
        };
        std::vector<Row> rows;
        for (const auto& r : kHead) rows.push_back({L.chin + r[0] * H, r[1] * H, r[2] * H, r[3] * H});
        const double y0 = L.chin;
        std::vector<Blob> face = {
            {y0 + 0.58 * H, kFront, 0.05 * H, 0.60, 0.025},                   // brow
            groove(y0 + 0.50 * H, kFront + 0.34, 0.05 * H, 0.18, 0.018),      // eye sockets, faint
            groove(y0 + 0.50 * H, kFront - 0.34, 0.05 * H, 0.18, 0.018),
            {y0 + 0.40 * H, kFront, 0.07 * H, 0.09, 0.045},                   // nose
            {y0 + 0.42 * H, kFront + 0.80, 0.06 * H, 0.28, 0.025},            // cheekbones
            {y0 + 0.42 * H, kFront - 0.80, 0.06 * H, 0.28, 0.025},
            {y0 + 0.16 * H, kFront + 1.05, 0.07 * H, 0.32, 0.02 + 0.03 * masc},   // jaw angles
            {y0 + 0.16 * H, kFront - 1.05, 0.07 * H, 0.32, 0.02 + 0.03 * masc},
            {y0 + 0.07 * H, kFront, 0.05 * H, 0.32, 0.04},                    // chin
                        groove(y0 + 0.62 * H, 0.0, 0.08 * H, 0.30, 0.030),                // temples
            groove(y0 + 0.62 * H, kPi, 0.08 * H, 0.30, 0.030),
        };
        B.loft(J::Head, rows, 2.15, 34, {}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, face, 56);
    }
    // Neck: a column with the neck muscles running to the throat.
    const double neckR = 0.021 * S * g * (0.88 + 0.12 * masc);
    {
        const Vec3 a = P(J::Neck) + Vec3{0, -0.03 * S, -0.004 * S}, c = P(J::Head) + Vec3{0, 0.22 * H, -0.03 * H};
        part(J::Neck, a, c, {1, 0, 0}, round_prof({{0.0, neckR * 1.14}, {0.45, neckR}, {1.0, neckR * 0.92}}, 1.05),
             {muscle(0.55, kFront, 0.12, 0.20, 0.06 * masc),                    // Adam's apple
              muscle(0.35, kFront + 0.75, 0.40, 0.22, 0.09),                   // neck muscles
              muscle(0.35, kFront - 0.75, 0.40, 0.22, 0.09),
              groove(0.30, kFront, 0.30, 0.22, 0.06)},                         // the throat's notch
             2.0, 16, 36);
    }

    // ── Chest: collarbones, trapezius, pectorals or breasts, lats, shoulder
    // blades, the shoulder balls in its upper corners. ──
    const double chestY = P(J::Chest).y, shoulderY = L.shoulder, abdY = P(J::Abdomen).y;
    const double ribHalfW = 0.5 * sw * (0.96 - 0.04 * fem) * std::sqrt(g);
    const Vec3 shL = P(J::ShoulderL);
    const double rCap = rUpper * 0.98;
    const double wSh = shL.x - (0.66 + 0.18 * fem) * rCap;   // up to the armpits; the deltoids make the shoulders' width
    const double wLo = std::min(ribHalfW * 0.86, wSh * (0.72 + 0.02 * fem));   // the ribs: a mild V, not a wedge
    const double D = std::max(ribHalfW * 0.56 * g, 0.9 * rCap);
    const double ribBot = abdY + 0.62 * (chestY - abdY);   // the chest piece ends under the pectorals
    {
        const double bot = ribBot, top = shoulderY + 0.05 * S;
        const double h = top - bot;
        auto Y = [&](double t) { return bot + h * t; };
        const double tSh = (shL.y - bot) / h;
        const std::vector<Row> rows = {
            {Y(0.00), 0, 0.50 * D, -0.50 * D},
            {Y(0.025), 0.80 * wLo, 0.74 * D, -0.74 * D},
            {Y(0.10), 1.00 * wLo, 0.88 * D, -0.86 * D},
            {Y(0.42), 0.55 * wLo + 0.45 * wSh, 0.98 * D, -0.95 * D},
            {Y(tSh - 0.10), wSh, 0.98 * D, -0.98 * D},
            // The trapezius slopes from the shoulders up to the neck.
            {Y(tSh + 0.25 * (1 - tSh)), 0.86 * wSh, 0.80 * D, -0.86 * D},
            {Y(tSh + 0.55 * (1 - tSh)), 0.58 * wSh + 0.3 * neckR, 0.56 * D, -0.66 * D},
            {Y(tSh + 0.80 * (1 - tSh)), 0.22 * wSh + 0.9 * neckR, 0.38 * D, -0.50 * D},
            {Y(0.975), 1.15 * neckR, 0.26 * D, -0.36 * D},
            {Y(1.00), 0, 0.05 * D, -0.15 * D},
        };
        const double pecY = Y(tSh - 0.36), bustY = Y(tSh - 0.33), clavY = Y(tSh + 0.02);
        const double pec = (0.12 + 0.12 * masc) * (1 - 0.65 * fem);
        std::vector<Blob> bl = {
            muscle(pecY, kFront + 0.50, 0.13 * h, 0.40, pec),                 // pectorals
            muscle(pecY, kFront - 0.50, 0.13 * h, 0.40, pec),
            groove(pecY - 0.13 * h, kFront + 0.50, 0.035 * h, 0.45, 0.05 * tone),   // their lower edge
            groove(pecY - 0.13 * h, kFront - 0.50, 0.035 * h, 0.45, 0.05 * tone),
            groove(pecY, kFront, 0.25 * h, 0.06, 0.045),                      // sternum
            groove(pecY + 0.04 * h, kFront + 1.02, 0.14 * h, 0.08, 0.05 * tone),   // pec / deltoid line
            groove(pecY + 0.04 * h, kFront - 1.02, 0.14 * h, 0.08, 0.05 * tone),
            muscle(clavY, kFront + 0.50, 0.03 * h, 0.30, 0.03),               // collarbones
            muscle(clavY, kFront - 0.50, 0.03 * h, 0.30, 0.03),
            groove(clavY + 0.02 * h, kFront, 0.04 * h, 0.12, 0.05),           // the notch between them
            muscle(Y(0.86), kBack + 0.62, 0.10 * h, 0.55, 0.10 * tone),       // trapezius
            muscle(Y(0.86), kBack - 0.62, 0.10 * h, 0.55, 0.10 * tone),
            muscle(Y(0.30), 0.10, 0.20 * h, 0.32, 0.07 * tone),                // lats
            muscle(Y(0.30), kPi - 0.10, 0.20 * h, 0.32, 0.07 * tone),
            muscle(Y(0.62), kBack + 0.58, 0.16 * h, 0.38, 0.08 * tone + 0.02),   // shoulder blades
            muscle(Y(0.62), kBack - 0.58, 0.16 * h, 0.38, 0.08 * tone + 0.02),
            groove(Y(0.62), kBack + 0.26, 0.20 * h, 0.07, 0.04 * tone),       // their inner edges
            groove(Y(0.62), kBack - 0.26, 0.20 * h, 0.07, 0.04 * tone),
            muscle(Y(0.72), kBack, 0.22 * h, 0.20, 0.05 * tone),              // the trapezius' diamond
            groove(Y(0.45), kBack, 0.55 * h, 0.06, 0.08),                     // spine
            muscle(bustY + 0.12 * h, kFront + 0.42, 0.14 * h, 0.36, 0.16 * fem),   // the breasts' upper slope
            muscle(bustY + 0.12 * h, kFront - 0.42, 0.14 * h, 0.36, 0.16 * fem),
            groove(bustY - 0.10 * h, kFront + 0.44, 0.04 * h, 0.30, 0.03 * fem),   // the fold under them
            groove(bustY - 0.10 * h, kFront - 0.44, 0.04 * h, 0.30, 0.03 * fem),
        };
        // The cut under the chest arches up in front, along the ribs.
        const double arch = 0.13 * h;
        B.loft(J::Chest, rows, 2.15, 44, {}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, bl, 72,
               [=](double& x, double& y, double& z) {
                   const double fall = std::clamp(1.0 - (y - bot) / (0.35 * h), 0.0, 1.0);
                   const double across = std::clamp(1.0 - (x / wLo) * (x / wLo), 0.0, 1.0);
                   const double front = std::clamp(z / D, 0.0, 1.0);
                   y += arch * fall * across * front;
               });
        // Breasts: round forms set into the chest's front, high and apart,
        // growing with a feminine build (hidden inside the chest when masculine).
        if (fem > 0.05) {
            const double r = (0.30 + 0.50 * fem) * 0.5 * (wSh + wLo) * 0.60;
            for (double sx : {1.0, -1.0}) {
                const double a = sx * 0.32, ca = std::cos(a), sa = std::sin(a);
                const Vec3 c{sx * 0.45 * (0.5 * (wSh + wLo)), bustY + 0.03 * h, 0.86 * D - 0.30 * r};
                B.ellipsoid(J::Chest, c, Vec3{ca, 0, -sa} * r, Vec3{0, 0.88 * r, 0}, Vec3{sa, 0, ca} * (0.98 * r), -0.18);
            }
        }
    }

    // ── Abdomen: the waist, the abdominals in three pairs, the obliques ──
    const double pelvisHalfW = (hipHalf + 0.74 * rThigh) * (0.98 + 0.04 * fem);
    const double waistHalfW = std::min(1.15 * wLo, pelvisHalfW * (0.88 - 0.18 * fem));
    const double pelvisTop = abdY - 0.022 * S;   // the pelvis starts lower: a short piece, like the figure's
    {
        const double bot = pelvisTop - 0.010 * S, top = ribBot + 0.05 * S;   // its top hides in the chest
        const double w = waistHalfW, d = w * 0.74 * g, wt = 0.97 * wLo, dt = 0.80 * D;
        const std::vector<Row> rows = {
            {bot, 0, 0.5 * d, -0.5 * d},
            {bot + 0.004 * S, 0.84 * w, 0.84 * d, -0.84 * d},
            {bot + 0.014 * S, w, d, -d},
            {bot + 0.40 * (top - bot), (0.97 - 0.06 * fem) * w, 1.02 * d, -(0.98 - 0.12 * fem) * d},
            {top - 0.016 * S, wt, dt, -0.95 * dt},
            {top - 0.004 * S, 0.86 * wt, 0.86 * dt, -0.82 * dt},
            {top, 0, 0.5 * dt, -0.5 * dt},
        };
        const double h = top - bot, ab = 0.02 + 0.085 * masc;   // a woman's belly stays smooth
        std::vector<Blob> bl;
        for (double t : {0.30, 0.55, 0.80})
            for (double side : {-1.0, 1.0}) bl.push_back({bot + t * h, kFront + side * 0.27, 0.11 * h, 0.21, ab, 2.6});
        for (double t : {0.425, 0.675}) bl.push_back(groove(bot + t * h, kFront, 0.03 * h, 0.40, 0.025 * tone));
        bl.push_back(groove(bot + 0.55 * h, kFront, 0.6 * h, 0.06, 0.05));            // the midline
        bl.push_back(groove(bot + 0.55 * h, kFront + 0.58, 0.5 * h, 0.07, 0.035 * tone));   // the abs' outer edge
        bl.push_back(groove(bot + 0.55 * h, kFront - 0.58, 0.5 * h, 0.07, 0.035 * tone));
        bl.push_back(muscle(bot + 0.40 * h, 0.22, 0.25 * h, 0.35, 0.06 * tone));     // obliques
        bl.push_back(muscle(bot + 0.40 * h, kPi - 0.22, 0.25 * h, 0.35, 0.06 * tone));
        bl.push_back(groove(bot + 0.5 * h, kBack, 0.6 * h, 0.09, 0.05));             // the spine's groove
        bl.push_back(muscle(bot + 0.5 * h, kBack + 0.30, 0.5 * h, 0.18, 0.05));      // the muscles beside it
        bl.push_back(muscle(bot + 0.5 * h, kBack - 0.30, 0.5 * h, 0.18, 0.05));
        B.loft(J::Abdomen, rows, 2.3, 34, {}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, bl, 72);
    }

    // ── Pelvis: short, from the belly's base to the crotch; glutes behind ──
    {
        const double top = pelvisTop, hipY = L.hip, crotch = L.hip - 0.045 * S;
        const double w = pelvisHalfW, d = w * (0.60 + 0.04 * fem) * g;
        const double wTop = std::min(0.90 * w, 1.04 * waistHalfW);
        const std::vector<Row> rows = {
            {crotch, 0, 0.28 * d, -0.30 * d},
            {crotch + 0.004 * S, 0.34 * w, 0.62 * d, -0.70 * d},
            {crotch + 0.016 * S, 0.52 * w, 0.82 * d, -(0.98 + 0.16 * fem) * d},
            {hipY, 0.86 * w, 0.92 * d, -(1.08 + 0.12 * fem) * d},
            {hipY + 0.50 * (top - hipY), std::min(0.94 * w, 1.12 * waistHalfW), 0.98 * d, -(1.02 + 0.06 * fem) * d},
            {top - 0.010 * S, wTop, 0.92 * d, -0.90 * d},
            {top - 0.002 * S, 0.84 * wTop, 0.76 * d, -0.74 * d},
            {top, 0, 0.40 * d, -0.40 * d},
        };
        const double h = top - crotch;
        const std::vector<Blob> bl = {
            muscle(crotch + 0.26 * h, kBack + 0.50, 0.28 * h, 0.50, 0.10 + 0.12 * fem),   // glutes
            muscle(crotch + 0.26 * h, kBack - 0.50, 0.28 * h, 0.50, 0.10 + 0.12 * fem),
            groove(crotch + 0.40 * h, kBack, 0.45 * h, 0.06, 0.06),                       // the cleft
            groove(crotch + 0.80 * h, kBack + 0.36, 0.07 * h, 0.10, 0.04),                // the sacrum's dimples
            groove(crotch + 0.80 * h, kBack - 0.36, 0.07 * h, 0.10, 0.04),
            groove(crotch + 0.12 * h, kBack + 0.50, 0.05 * h, 0.40, 0.05 * fem + 0.02),   // the fold under the glutes
            groove(crotch + 0.12 * h, kBack - 0.50, 0.05 * h, 0.40, 0.05 * fem + 0.02),
            muscle(crotch + 0.75 * h, kFront, 0.22 * h, 0.50, 0.04),                      // lower belly
            groove(crotch + 0.55 * h, kFront + 0.72, 0.35 * h, 0.08, 0.04 * tone),        // the groin's lines
            groove(crotch + 0.55 * h, kFront - 0.72, 0.35 * h, 0.08, 0.04 * tone),
        };
        // Behind, the piece hangs lower: the glutes come down over the thighs'
        // backs, so the cut under them runs along the fold, as on the figure.
        const double drop = (0.035 + 0.025 * fem) * S;
        B.loft(J::Pelvis, rows, 2.5, 26, {}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, bl, 64,
               [=](double&, double& y, double& z) {
                   const double low = std::clamp(1.0 - (y - crotch) / (0.75 * h), 0.0, 1.0);
                   const double back = std::clamp(-z / d, 0.0, 1.0);
                   y -= drop * low * low * back * back;
               });
    }

    // ── Limbs, both sides ──
    for (int side : {+1, -1}) {
        const bool left = side > 0;
        auto pick = [&](J l, J r) { return left ? l : r; };
        const J clav = pick(J::ClavicleL, J::ClavicleR), shoulder = pick(J::ShoulderL, J::ShoulderR),
                elbow = pick(J::ElbowL, J::ElbowR), wrist = pick(J::WristL, J::WristR),
                hip = pick(J::HipL, J::HipR), knee = pick(J::KneeL, J::KneeR),
                ankle = pick(J::AnkleL, J::AnkleR), toe = pick(J::ToeL, J::ToeR);
        const Vec3 sh = P(shoulder), el = P(elbow), wr = P(wrist), hp = P(hip), kn = P(knee), an = P(ankle), to = P(toe);
        const Vec3 out{double(side), 0, 0};
        auto toward = [](const Vec3& a, const Vec3& c, double d) { return a + normalize(c - a) * d; };

        // Shoulder ball in the chest's socket (rides on the clavicle, selects the shoulder).
        B.sphere(clav, sh, rCap * 0.80);
        B.picks(shoulder);

        // Upper arm: the deltoid's three heads over the top, biceps in front,
        // triceps behind, the groove between them on the outside.
        {
            // The deltoid caps the shoulder ball, as on the figure.
            const Vec3 a = toward(sh, el, -0.55 * rCap), c = toward(el, sh, 0.55 * rElbow);
            part(shoulder, a, c, out,
                 {{-0.02, 0, 0, 0}, {0.0, 0.62 * rCap, 0.62 * rCap, -0.62 * rCap}, {0.05, 0.95 * rCap, 0.92 * rCap, -0.92 * rCap},
                  {0.14, 1.06 * rUpper, 1.04 * rUpper, -1.04 * rUpper}, {0.30, 1.00 * rUpper, 1.0 * rUpper, -1.0 * rUpper},
                  {0.64, 0.80 * rUpper, 0.80 * rUpper, -0.80 * rUpper}, {1.0, 1.10 * rElbow, 1.15 * rElbow, -1.15 * rElbow},
                  {1.016, 1.0 * rElbow, 1.04 * rElbow, -1.04 * rElbow}, {1.032, 0.7 * rElbow, 0.72 * rElbow, -0.72 * rElbow},
                  {1.04, 0, 0, 0}},
                 {muscle(0.16, 0.0, 0.14, 0.80, 0.12 * tone + 0.05),           // deltoid, side
                  muscle(0.16, kFront * 0.6, 0.13, 0.45, 0.12 * tone),          // and front
                  muscle(0.16, kBack * 0.6, 0.13, 0.45, 0.10 * tone),           // and back
                  groove(0.36, 0.0, 0.06, 1.6, 0.07 * tone),                    // the deltoid's lower edge
                  muscle(0.60, kFront, 0.17, 0.50, 0.16 + 0.16 * masc),         // biceps
                  muscle(0.48, kBack, 0.22, 0.55, 0.14 + 0.10 * masc),          // triceps
                  groove(0.60, 0.15, 0.22, 0.12, 0.08 * tone),                  // between them, outside
                  groove(0.60, kPi - 0.15, 0.22, 0.12, 0.05 * tone)},           // and inside
                 2.1, 34, 48);
        }
        // Elbow: a double hinge, one knuckle on each side of the joint.
        {
            const Vec3 d = normalize(wr - el);
            B.sphere(shoulder, el - d * (0.42 * rElbow), 0.86 * rElbow);
            B.picks(elbow);
            B.sphere(elbow, el + d * (0.30 * rElbow), 0.84 * rElbow);
        }
        // Forearm: full below the elbow, tapering and flattening to the wrist.
        {
            const Vec3 a = toward(el, wr, 0.45 * rElbow), c = toward(wr, el, 0.55 * rWrist);
            part(elbow, a, c, out,
                 {{-0.04, 0, 0, 0}, {-0.032, 0.62 * rFore, 0.62 * rFore, -0.6 * rFore}, {-0.016, 0.9 * rFore, 0.9 * rFore, -0.86 * rFore},
                  {0.0, 0.98 * rFore, rFore, -0.95 * rFore}, {0.25, 1.00 * rFore, 1.02 * rFore, -0.92 * rFore},
                  {0.68, 0.62 * rFore, 0.85 * rWrist * 1.25, -0.8 * rWrist * 1.25},
                  {1.0, 0.80 * rWrist, 1.15 * rWrist, -1.10 * rWrist}, {1.016, 0.72 * rWrist, 1.04 * rWrist, -0.99 * rWrist},
                  {1.032, 0.50 * rWrist, 0.72 * rWrist, -0.68 * rWrist}, {1.04, 0, 0, 0}},
                 {muscle(0.22, kFront * 0.45, 0.17, 0.42, 0.28 * tone + 0.05),   // brachioradialis
                  muscle(0.25, kPi * 0.82, 0.19, 0.48, 0.18 * tone),             // flexors
                  muscle(0.25, kBack * 0.5, 0.20, 0.42, 0.10 * tone),            // extensors
                  groove(0.45, kFront * 0.05, 0.30, 0.10, 0.05 * tone),
                  groove(0.40, kPi * 0.95, 0.25, 0.10, 0.04 * tone)},
                 2.2, 30, 48);
        }
        // Wrist: a small ball.
        B.sphere(wrist, wr, 0.78 * rWrist);

        // Hand: a palm block, four two-piece finger blocks with a relaxed
        // curl toward the palm, and a thumb in front. Palm toward the body.
        {
            const double h = hand;
            const double pl = 0.46 * h;
            const double pt = 0.075 * h, pw = 0.20 * h;
            const std::vector<Row> palm = {
                {0.03 * h, 0, 0.45 * pw, -0.45 * pw},
                {0.06 * h, 0.75 * pt, 0.70 * pw, -0.70 * pw},
                {0.16 * h, 0.95 * pt, 0.92 * pw, -0.88 * pw},
                {0.34 * h, 1.00 * pt, 1.00 * pw, -0.98 * pw},
                {pl - 0.03 * h, 0.92 * pt, 0.98 * pw, -0.96 * pw},
                {pl, 0.70 * pt, 0.85 * pw, -0.82 * pw},
                {pl + 0.012 * h, 0, 0.55 * pw, -0.55 * pw},
            };
            B.loft(wrist, palm, 2.6, 16, wr, {0, -1, 0}, {double(side), 0, 0}, {0, 0, 1},
                   {{0.20 * h, kPi - 0.5, 0.08 * h, 0.5, 0.18}, {0.40 * h, 0.0, 0.05 * h, 1.2, 0.06}}, 28);
            const double inward = -double(side);    // toward the palm
            struct Finger { double z, len, r; };
            const Finger fingers[] = {{0.70, 0.94, 1.0}, {0.24, 1.0, 1.02}, {-0.22, 0.95, 0.97}, {-0.66, 0.78, 0.86}};
            for (const Finger& f : fingers) {
                const double L1 = 0.28 * h * f.len, L2 = 0.25 * h * f.len, r = 0.05 * h * f.r;
                const Vec3 k0 = wr + Vec3{0, -(pl - 0.02 * h), f.z * pw};
                const double a1 = 0.16, a2 = 0.52;
                const Vec3 d1 = normalize(Vec3{inward * std::sin(a1), -std::cos(a1), 0.04 * f.z});
                const Vec3 k1 = k0 + d1 * L1;
                const Vec3 d2 = normalize(Vec3{inward * std::sin(a2), -std::cos(a2), 0.02 * f.z});
                B.limb(wrist, k0 - d1 * (0.5 * r), k1, r, 0.92 * r, {0, 0, 1}, 0.95);
                B.limb(wrist, k1 - d2 * (0.35 * r), k1 + d2 * L2, 0.90 * r, 0.75 * r, {0, 0, 1}, 0.95);
            }
            {
                const double r = 0.055 * h;
                const Vec3 t0 = wr + Vec3{inward * 0.35 * pt, -0.14 * h, 0.70 * pw};
                const Vec3 d1 = normalize(Vec3{inward * 0.35, -0.75, 0.55});
                const Vec3 t1 = t0 + d1 * (0.24 * h);
                const Vec3 d2 = normalize(Vec3{inward * 0.55, -0.80, 0.25});
                B.limb(wrist, t0, t1, r, 0.85 * r, {double(side), 0, 0}, 0.9);
                B.limb(wrist, t1 - d2 * (0.3 * r), t1 + d2 * (0.19 * h), 0.85 * r, 0.70 * r, {double(side), 0, 0}, 0.9);
            }
        }

        // Leg: a hip ball sunk in the pelvis; a thigh whose top rises over the
        // hip on the outside, as on the figure; a knee joint with its cap; a
        // calf; an ankle ball and a shoe-like foot.
        B.sphere(hip, hp, rThigh * 0.62);
        {
            const Vec3 a = toward(hp, kn, -0.30 * rThigh), c = toward(kn, hp, 0.62 * rKnee);
            part(hip, a, c, out,
                 round_prof({{0.0, rThigh * 0.86}, {0.14, rThigh * 0.98}, {0.30, rThigh * 0.95}, {0.66, rThigh * 0.72},
                             {1.0, rKnee * 1.10}}, 0.98, 2.6),
                 {{0.10, 0.10, 0.16, 0.80, 0.06 + 0.05 * fem, 2.4},            // over the hip, outside
                  muscle(0.48, kFront, 0.24, 0.42, 0.10 * tone + 0.03),         // rectus femoris
                  muscle(0.50, 0.55, 0.26, 0.42, 0.12 * tone),                  // vastus lateralis
                  muscle(0.83, kPi - 0.70, 0.11, 0.36, 0.20 * tone),            // vastus medialis
                  groove(0.50, kFront * 0.62, 0.30, 0.08, 0.04 * tone),
                  groove(0.30, kPi - 0.35, 0.40, 0.10, 0.04 * tone),            // the sartorius line
                  muscle(0.45, kBack, 0.28, 0.55, 0.08 * tone),                 // hamstrings
                  groove(0.55, kBack, 0.30, 0.07, 0.03 * tone),
                  muscle(0.16, kPi, 0.18, 0.45, 0.06)},                         // adductors
                 2.1, 36, 56,
                 // The top is cut on a slant, high over the hip outside and low at
                 // the crotch, so the pelvis reads as a short brief.
                 [len = length(kn - hp)](double& x, double& y, double&) {
                     const double fall = std::clamp(1.0 - y / (0.32 * len), 0.0, 1.0);
                     y -= 0.55 * x * fall * fall * (3 - 2 * fall);
                 });
        }
        {
            // A double hinge, and the kneecap as its own plate in front.
            const double bK = rKnee * 0.92;
            const Vec3 d = normalize(an - kn);
            B.ellipsoid(hip, kn - d * (0.40 * bK), {bK * side, 0, 0}, {0, 0.75 * bK, 0}, {0, 0, bK});
            B.picks(knee);
            B.ellipsoid(knee, kn + d * (0.30 * bK), {bK * side, 0, 0}, {0, 0.75 * bK, 0}, {0, 0, bK});
            B.ellipsoid(knee, kn + Vec3{0, 0.05 * bK, 0.80 * bK}, {0.80 * bK * side, 0, 0}, {0, 1.05 * bK, 0}, {0, 0, 0.40 * bK});
        }
        {
            const Vec3 a = toward(kn, an, 0.55 * rKnee), c = toward(an, kn, 0.95 * rAnkle);
            part(knee, a, c, out,
                 round_prof({{0.0, rShin * 0.90}, {0.25, rShin * 0.94}, {0.62, rShin * 0.62}, {1.0, rAnkle * 1.2}}, 0.92),
                 {muscle(0.26, kBack - 0.75, 0.17, 0.48, 0.30 * tone + 0.08),   // calf, inner head
                  muscle(0.30, kBack + 0.75, 0.15, 0.45, 0.24 * tone + 0.06),   // outer head
                  groove(0.28, kBack, 0.18, 0.07, 0.05 * tone),                 // between them
                  muscle(0.55, kBack, 0.20, 0.7, 0.10),                         // soleus
                  muscle(0.35, kFront * 0.45, 0.28, 0.28, 0.08 * tone),         // tibialis
                  groove(0.40, kFront * 0.95, 0.45, 0.10, 0.05)},               // the shin's edge
                 2.1, 32, 48);
        }
        const double bA = rAnkle * 0.95;
        B.sphere(ankle, an, bA);
        {
            const double f = foot, a = an.y, ballZ = to.z;
            const Vec3 o{an.x, 0, 0};
            const double w = 0.18 * f * legK;
            const std::vector<Row> heel = {
                {-0.16 * f, 0, 0.45 * a, 0.25 * a},
                {-0.145 * f, 0.62 * w, 0.80 * a, 0.0},
                {-0.09 * f, 0.78 * w, 1.10 * a, 0.0},
                {0.10 * f, 0.88 * w, 1.20 * a, 0.0},
                {ballZ - 0.05 * f, 1.00 * w, 0.80 * a, 0.0},
                {ballZ, 1.00 * w, 0.68 * a, 0.0},
                {ballZ + 0.004 * f, 0, 0.36 * a, 0.1 * a},
            };
            B.loft(ankle, heel, 2.6, 18, o, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {}, 28);
            const double T = 0.85 * f;
            auto Z = [&](double k) { return ballZ + (T - ballZ) * k; };
            // The ball of the foot, then five toes, the big toe inside.
            const std::vector<Row> pad = {
                {ballZ - 0.004 * f, 0, 0.36 * a, 0.1 * a},
                {Z(0.00), 0.97 * w, 0.62 * a, 0.0},
                {Z(0.22), 0.94 * w, 0.48 * a, 0.0},
                {Z(0.40), 0.86 * w, 0.34 * a, 0.0},
                {Z(0.44), 0, 0.20 * a, 0.05 * a},
            };
            B.loft(toe, pad, 2.6, 12, o, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {}, 28);
            struct Toe { double x, back, r; };   // x across (+ outside), tip setback in feet, radius in w
            const Toe toes[] = {{-0.58, 0.00, 0.27}, {-0.14, 0.02, 0.18}, {0.20, 0.05, 0.17}, {0.50, 0.08, 0.16}, {0.76, 0.12, 0.14}};
            for (const Toe& q : toes) {
                const double r = q.r * w;
                const Vec3 base{an.x + side * q.x * w, 1.08 * r, Z(0.22)};
                const Vec3 tipP{an.x + side * q.x * w * 1.04, 0.95 * r, T - q.back * f - 0.6 * r};
                B.limb(toe, base, tipP, r, 0.85 * r, {1, 0, 0}, 1.1);
            }
        }
    }
    return m;
}

}  // namespace
}  // namespace mannequin

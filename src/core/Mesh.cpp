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

Mesh build_wooden_mesh(const Skeleton& s, const BodyParams& b);

}  // namespace

Mesh build_mannequin_mesh(const Skeleton& s, const BodyParams& b) {
    return b.style == BodyStyle::Anatomical ? build_action_figure_mesh(s, b) : build_wooden_mesh(s, b);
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

}  // namespace
}  // namespace mannequin

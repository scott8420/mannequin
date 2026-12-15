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

        auto tri = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            // Wind so the face points away from a point inside the (convex) part.
            const Vec3 pa = m_.vertices[a].position, pb = m_.vertices[b].position, pc = m_.vertices[c].position;
            const Vec3 n = cross(pb - pa, pc - pa);
            if (dot(n, (pa + pb + pc) * (1.0 / 3) - inside) < 0) std::swap(b, c);
            m_.indices.insert(m_.indices.end(), {a, b, c});
        };
        for (int k = 0; k < around; ++k) tri(south, ring(1, k), ring(1, k + 1));
        for (int r = 1; r < rows; ++r)
            for (int k = 0; k < around; ++k) {
                tri(ring(r, k), ring(r + 1, k), ring(r + 1, k + 1));
                tri(ring(r, k), ring(r + 1, k + 1), ring(r, k + 1));
            }
        for (int k = 0; k < around; ++k) tri(north, ring(rows, k + 1), ring(rows, k));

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
    struct Blob { double y, th, sy, sth, amount; };
    // By default rows stack up y with front toward +z; origin/U/X/Zd put the
    // loft in any frame (U along the rows, X across, Zd front).
    void loft(J joint, const std::vector<Row>& ctl, double n, int samples = 18, const Vec3& origin = {},
              const Vec3& U = {0, 1, 0}, const Vec3& X = {1, 0, 0}, const Vec3& Zd = {0, 0, 1},
              const std::vector<Blob>& blobs = {}, int around = kAround) {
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
        auto at = [&](double x, double y, double z) { return origin + U * y + X * x + Zd * z; };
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
                k += b.amount * std::exp(-0.5 * (e * e + f * f));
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
// Modelled on the grey jointed figures artists pose: a sculpted, faceless
// head; a chest with pectorals (breasts on a feminine build) and shoulder
// balls set in its corners; an abdomen with the abdominal muscles; a pelvis
// with glutes; muscled limbs cut at the joints like the figure's own parts;
// hands with finger blocks and a thumb; shoe-like feet. Masculine and
// feminine forms blend with `build`. Every part stays rigid on one joint.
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
    const double sw = L.shoulder_width;
    const double hipHalf = P(J::HipL).x;
    const double upper = L.shoulder - L.elbow, fore = L.elbow - L.wrist, hand = L.wrist - L.fingertip;
    const double thigh = L.hip - L.knee, shin = L.knee - L.ankle, foot = L.foot_length;
    const double armK = g * (0.86 + 0.16 * masc);
    const double legK = g * (0.95 + 0.06 * fem);
    const double rUpper = 0.155 * upper * armK, rElbow = 0.085 * upper * armK;
    const double rFore = 0.155 * fore * armK, rWrist = 0.080 * fore * armK;
    const double rThigh = 0.235 * thigh * legK, rKnee = 0.105 * thigh * legK;
    const double rShin = 0.155 * shin * legK, rAnkle = 0.064 * shin * legK;

    // A part between two points: rows given as (t along a..b, lateral half
    // width, front, back) in metres; X is the side away from the body's centre
    // line (`out`), Zd the figure's front.
    auto part = [&](J joint, const Vec3& a, const Vec3& c, const Vec3& out, const std::vector<std::array<double, 4>>& prof,
                    const std::vector<Blob>& blobs, double n, int samples, int around) {
        const Vec3 U = normalize(c - a);
        Vec3 X = out - U * dot(out, U);
        X = normalize(X);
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
        B.loft(joint, rows, n, samples, a, U, X, Z, bl, around);
    };
    // A round section r at t, with flat-ish rounded caps at both ends.
    auto round_prof = [](std::vector<std::pair<double, double>> pts, double flat = 1.0) {
        std::vector<std::array<double, 4>> out;
        const auto& f = pts.front();
        const auto& l = pts.back();
        out.push_back({f.first, 0, 0, 0});
        out.push_back({f.first + 0.01, 0.70 * f.second * flat, 0.70 * f.second, -0.70 * f.second});
        out.push_back({f.first + 0.03, 0.93 * f.second * flat, 0.93 * f.second, -0.93 * f.second});
        for (const auto& [t, r] : pts) out.push_back({t, r * flat, r, -r});
        out.push_back({l.first + 0.02, 0.93 * l.second * flat, 0.93 * l.second, -0.93 * l.second});
        out.push_back({l.first + 0.035, 0.70 * l.second * flat, 0.70 * l.second, -0.70 * l.second});
        out.push_back({l.first + 0.045, 0, 0, 0});
        // The first point's caps go before it.
        out[1][0] = f.first - 0.035;
        out[2][0] = f.first - 0.02;
        out[0][0] = f.first - 0.045;
        return out;
    };

    // ── Head: an egg with a jaw and chin, a brow, cheekbones and a hint of a
    // nose; no face. ──
    {
        static constexpr double kHead[][4] = {
            {0.00, 0.00, 0.26, 0.20},
            {0.03, 0.11, 0.34, 0.06},
            {0.10, 0.19, 0.38, -0.06},
            {0.22, 0.25, 0.40, -0.22},
            {0.38, 0.29, 0.42, -0.34},
            {0.56, 0.31, 0.42, -0.41},
            {0.72, 0.305, 0.37, -0.41},
            {0.86, 0.26, 0.28, -0.35},
            {0.95, 0.17, 0.16, -0.23},
            {1.00, 0.00, -0.04, -0.04},
        };
        std::vector<Row> rows;
        for (const auto& r : kHead) rows.push_back({L.chin + r[0] * H, r[1] * H, r[2] * H, r[3] * H});
        const double y0 = L.chin;
        const std::vector<Blob> face = {
            {y0 + 0.40 * H, kFront, 0.07 * H, 0.10, 0.07},                 // nose
            {y0 + 0.58 * H, kFront, 0.035 * H, 0.55, 0.025},               // brow
            {y0 + 0.50 * H, kFront + 0.36, 0.05 * H, 0.16, -0.045},        // eye sockets
            {y0 + 0.50 * H, kFront - 0.36, 0.05 * H, 0.16, -0.045},
            {y0 + 0.42 * H, kFront + 0.80, 0.05 * H, 0.25, 0.035},         // cheekbones
            {y0 + 0.42 * H, kFront - 0.80, 0.05 * H, 0.25, 0.035},
            {y0 + 0.07 * H, kFront, 0.05 * H, 0.30, 0.05},                 // chin
            {y0 + 0.16 * H, 0.0, 0.07 * H, 0.35, 0.03 * masc},             // jaw angles
            {y0 + 0.16 * H, kPi, 0.07 * H, 0.35, 0.03 * masc},
        };
        B.loft(J::Head, rows, 2.05, 26, {}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, face, 40);
    }
    // Neck: a column slightly forward-leaning, the throat's notch in front.
    const double neckR = 0.026 * S * g * (0.90 + 0.12 * masc);
    {
        const Vec3 a = P(J::Neck) + Vec3{0, -0.025 * S, -0.004 * S}, c = P(J::Head) + Vec3{0, 0.22 * H, -0.03 * H};
        part(J::Neck, a, c, {1, 0, 0},
             round_prof({{0.0, neckR * 1.12}, {0.45, neckR}, {1.0, neckR * 0.92}}, 1.05),
             {{0.55, kFront, 0.15, 0.25, 0.05 * masc},                       // Adam's apple
              {0.25, kFront + 0.7, 0.25, 0.25, 0.05}, {0.25, kFront - 0.7, 0.25, 0.25, 0.05}},  // neck muscles
             2.0, 12, 28);
    }

    // ── Chest: rib cage, pectorals or breasts, trapezius sloping to the neck,
    // shoulder blades; sockets for the shoulder balls in its upper corners. ──
    const double chestY = P(J::Chest).y, shoulderY = L.shoulder, abdY = P(J::Abdomen).y;
    const double ribHalfW = 0.5 * sw * (0.80 - 0.06 * fem) * std::sqrt(g);
    const Vec3 shL = P(J::ShoulderL);
    const double rCap = rUpper * 0.98;
    const double wSh = shL.x - 0.50 * rCap;
    const double wLo = std::min(ribHalfW * (0.86 - 0.08 * fem), wSh * (0.64 - 0.06 * fem));
    const double D = std::max(ribHalfW * 0.56 * g, 0.9 * rCap);
    const double ribBot = abdY + 0.62 * (chestY - abdY);   // the chest piece ends under the pectorals
    {
        const double bot = ribBot, top = shoulderY + 0.045 * S;
        auto Y = [&](double t) { return bot + (top - bot) * t; };
        const double tSh = (shL.y - bot) / (top - bot);
        const std::vector<Row> rows = {
            {Y(0.00), 0, 0.55 * D, -0.55 * D},
            {Y(0.03), 0.88 * wLo, 0.80 * D, -0.80 * D},
            {Y(0.12), 1.00 * wLo, 0.88 * D, -0.86 * D},
            {Y(0.42), 0.35 * wLo + 0.65 * wSh, 0.98 * D, -0.95 * D},
            {Y(tSh - 0.10), wSh, 0.98 * D, -0.98 * D},
            {Y(tSh + 0.06), 0.90 * wSh, 0.80 * D, -0.86 * D},
            {Y(0.86), 0.55 * wSh, 0.50 * D, -0.62 * D},      // trapezius slope
            {Y(0.96), 1.25 * neckR, 0.30 * D, -0.40 * D},
            {Y(1.00), 0, 0.05 * D, -0.15 * D},
        };
        const double pecY = Y(tSh - 0.36), bustY = Y(tSh - 0.50);
        std::vector<Blob> bl = {
            {pecY, kFront + 0.52, 0.11 * (top - bot), 0.40, (0.10 + 0.12 * masc) * (1 - 0.6 * fem)},   // pectorals
            {pecY, kFront - 0.52, 0.11 * (top - bot), 0.40, (0.10 + 0.12 * masc) * (1 - 0.6 * fem)},
            {pecY, kFront, 0.20 * (top - bot), 0.07, -0.03},                     // sternum
            {Y(0.30), 0.18, 0.18 * (top - bot), 0.30, 0.05 * masc},             // lats
            {Y(0.30), kPi - 0.18, 0.18 * (top - bot), 0.30, 0.05 * masc},
            {Y(0.62), kBack + 0.55, 0.16 * (top - bot), 0.40, 0.05},             // shoulder blades
            {Y(0.62), kBack - 0.55, 0.16 * (top - bot), 0.40, 0.05},
            {Y(0.50), kBack, 0.40 * (top - bot), 0.08, -0.04},                   // spine
            {bustY, kFront + 0.46, 0.12 * (top - bot), 0.27, 0.55 * fem},        // breasts
            {bustY, kFront - 0.46, 0.12 * (top - bot), 0.27, 0.55 * fem},
        };
        B.loft(J::Chest, rows, 2.15, 30, {}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, bl, 48);
    }

    // ── Abdomen: the waist, the abdominal muscles, the obliques ──
    const double pelvisHalfW = (hipHalf + 0.74 * rThigh) * (0.98 - 0.02 * fem);
    const double waistHalfW = std::min(0.80 * wLo, std::max(0.60 * wLo, 0.68 * pelvisHalfW)) * (1.0 - 0.06 * fem);
    const double pelvisTop = abdY - 0.005 * S;
    {
        const double bot = pelvisTop - 0.012 * S, top = ribBot + 0.015 * S;
        const double w = waistHalfW, d = w * 0.74 * g, wt = 0.97 * wLo, dt = 0.80 * D;
        const std::vector<Row> rows = {
            {bot, 0, 0.5 * d, -0.5 * d},
            {bot + 0.004 * S, 0.90 * w, 0.90 * d, -0.88 * d},
            {bot + 0.014 * S, w, d, -d},
            {bot + 0.40 * (top - bot), 0.98 * w, 1.02 * d, -0.98 * d},
            {top - 0.016 * S, wt, dt, -0.95 * dt},
            {top - 0.004 * S, 0.92 * wt, 0.90 * dt, -0.86 * dt},
            {top, 0, 0.5 * dt, -0.5 * dt},
        };
        const double h = top - bot, ab = 0.06 + 0.07 * masc;
        std::vector<Blob> bl;
        for (double t : {0.25, 0.52, 0.78})
            for (double side : {-1.0, 1.0}) bl.push_back({bot + t * h, kFront + side * 0.28, 0.09 * h, 0.20, ab});
        bl.push_back({bot + 0.5 * h, kFront, 0.6 * h, 0.07, -0.03});            // the midline
        bl.push_back({bot + 0.45 * h, 0.25, 0.25 * h, 0.35, 0.04});              // obliques
        bl.push_back({bot + 0.45 * h, kPi - 0.25, 0.25 * h, 0.35, 0.04});
        bl.push_back({bot + 0.5 * h, kBack, 0.6 * h, 0.10, -0.04});              // the spine's groove
        B.loft(J::Abdomen, rows, 2.3, 26, {}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, bl, 48);
    }

    // ── Pelvis: the hips, the lower belly, the glutes ──
    {
        const double top = pelvisTop, hipY = L.hip, crotch = L.hip - 0.055 * S;
        const double w = pelvisHalfW, d = w * (0.60 + 0.04 * fem) * g;
        const std::vector<Row> rows = {
            {crotch, 0, 0.28 * d, -0.30 * d},
            {crotch + 0.004 * S, 0.46 * w, 0.62 * d, -0.64 * d},
            {crotch + 0.018 * S, 0.86 * w, 0.84 * d, -0.95 * d},
            {hipY, w, 0.94 * d, -1.08 * d},
            {hipY + 0.45 * (top - hipY), 0.97 * w, 0.98 * d, -1.0 * d},
            {top - 0.010 * S, std::max(1.04 * waistHalfW, 0.80 * w), 0.92 * d, -0.90 * d},
            {top - 0.002 * S, 0.88 * std::max(1.04 * waistHalfW, 0.80 * w), 0.78 * d, -0.76 * d},
            {top, 0, 0.40 * d, -0.40 * d},
        };
        const double h = top - crotch;
        const std::vector<Blob> bl = {
            {crotch + 0.35 * h, kBack + 0.50, 0.25 * h, 0.45, 0.11 + 0.05 * fem},   // glutes
            {crotch + 0.35 * h, kBack - 0.50, 0.25 * h, 0.45, 0.11 + 0.05 * fem},
            {crotch + 0.45 * h, kBack, 0.40 * h, 0.07, -0.05},                       // the cleft
            {crotch + 0.70 * h, kFront, 0.25 * h, 0.55, 0.04},                       // lower belly
        };
        B.loft(J::Pelvis, rows, 2.5, 22, {}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, bl, 48);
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
        B.sphere(clav, sh, rCap);
        B.picks(shoulder);

        // Upper arm: the deltoid's cap over the top, biceps in front, triceps behind.
        {
            const Vec3 a = toward(sh, el, 0.10 * rCap), c = toward(el, sh, 0.55 * rElbow);
            const double r0 = rUpper * 1.10;
            part(shoulder, a, c, out,
                 round_prof({{0.0, r0}, {0.22, rUpper * 1.02}, {0.60, rUpper * 0.82}, {1.0, rElbow * 1.15}}, 0.95),
                 {{0.14, 0.0, 0.15, 0.9, 0.22},             // deltoid
                  {0.55, kFront, 0.18, 0.55, 0.14 + 0.12 * masc},   // biceps
                  {0.40, kBack, 0.22, 0.6, 0.14},           // triceps
                  {0.30, kFront + 0.6, 0.12, 0.35, 0.05}},  // deltoid front edge
                 2.1, 22, 32);
        }
        // Elbow: a small double-joint barrel.
        B.ellipsoid(elbow, el, {rElbow * 0.95 * side, 0, 0}, {0, rElbow * 1.05, 0}, {0, 0, rElbow * 0.95});
        // Forearm: full below the elbow, tapering and flattening to the wrist.
        {
            const Vec3 a = toward(el, wr, 0.45 * rElbow), c = toward(wr, el, 0.55 * rWrist);
            part(elbow, a, c, out,
                 {{-0.045, 0, 0, 0}, {-0.03, 0.75 * rFore, 0.75 * rFore, -0.7 * rFore}, {0.0, 0.98 * rFore, rFore, -0.95 * rFore},
                  {0.25, 1.00 * rFore, 1.02 * rFore, -0.92 * rFore}, {0.68, 0.62 * rFore, 0.85 * rWrist * 1.25, -0.8 * rWrist * 1.25},
                  {1.0, 0.80 * rWrist, 1.15 * rWrist, -1.10 * rWrist}, {1.03, 0.6 * rWrist, 0.9 * rWrist, -0.85 * rWrist},
                  {1.045, 0, 0, 0}},
                 {{0.20, kFront * 0.5, 0.16, 0.45, 0.20},   // brachioradialis
                  {0.22, kPi * 0.85, 0.18, 0.5, 0.12}},     // flexors
                 2.2, 20, 32);
        }
        // Wrist: a small ball.
        B.sphere(wrist, wr, 0.78 * rWrist);

        // Hand: a palm block, four two-piece finger blocks with a relaxed
        // curl toward the palm, and a thumb in front. Palm toward the body.
        {
            const double h = hand;
            const double pl = 0.46 * h;                         // palm length
            const double pt = 0.075 * h, pw = 0.20 * h;         // half thickness (x), half width (z)
            const std::vector<Row> palm = {
                {0.03 * h, 0, 0.45 * pw, -0.45 * pw},
                {0.06 * h, 0.75 * pt, 0.70 * pw, -0.70 * pw},
                {0.16 * h, 0.95 * pt, 0.92 * pw, -0.88 * pw},
                {0.34 * h, 1.00 * pt, 1.00 * pw, -0.98 * pw},
                {pl - 0.03 * h, 0.92 * pt, 0.98 * pw, -0.96 * pw},
                {pl, 0.70 * pt, 0.85 * pw, -0.82 * pw},
                {pl + 0.012 * h, 0, 0.55 * pw, -0.55 * pw},
            };
            // The thenar pad swells the palm side (toward the body: -X here).
            B.loft(wrist, palm, 2.6, 14, wr, {0, -1, 0}, {double(side), 0, 0}, {0, 0, 1},
                   {{0.20 * h, kPi - 0.5, 0.08 * h, 0.5, 0.18}}, 24);
            const double inward = -double(side);    // toward the palm
            struct Finger { double z, len, r; };
            const Finger fingers[] = {{0.70, 0.94, 1.0}, {0.24, 1.0, 1.02}, {-0.22, 0.95, 0.97}, {-0.66, 0.78, 0.86}};
            for (const Finger& f : fingers) {
                const double L1 = 0.28 * h * f.len, L2 = 0.25 * h * f.len, r = 0.05 * h * f.r;
                const Vec3 k0 = wr + Vec3{0, -(pl - 0.02 * h), f.z * pw};
                const double a1 = 0.16, a2 = 0.52;   // radians of curl
                const Vec3 d1 = normalize(Vec3{inward * std::sin(a1), -std::cos(a1), 0.04 * f.z});
                const Vec3 k1 = k0 + d1 * L1;
                const Vec3 d2 = normalize(Vec3{inward * std::sin(a2), -std::cos(a2), 0.02 * f.z});
                B.limb(wrist, k0 - d1 * (0.5 * r), k1, r, 0.92 * r, {0, 0, 1}, 0.95);
                B.limb(wrist, k1 - d2 * (0.35 * r), k1 + d2 * L2, 0.90 * r, 0.75 * r, {0, 0, 1}, 0.95);
            }
            // Thumb: from the heel of the palm, forward and down, bending in.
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

        // Leg: a hip ball sunk in the pelvis, a muscled thigh, a knee joint
        // with its cap, a calf, an ankle ball and a shoe-like foot.
        B.sphere(hip, hp, rThigh * 0.62);
        {
            const Vec3 a = toward(hp, kn, -0.18 * rThigh), c = toward(kn, hp, 0.62 * rKnee);
            part(hip, a, c, out,
                 round_prof({{0.0, rThigh * 0.72}, {0.16, rThigh * 0.98}, {0.62, rThigh * 0.74}, {1.0, rKnee * 1.25}}, 0.98),
                 {{0.45, kFront, 0.25, 0.55, 0.12 + 0.06 * masc},       // rectus femoris
                  {0.50, 0.45, 0.25, 0.45, 0.12},                       // vastus lateralis
                  {0.84, kPi - 0.65, 0.10, 0.38, 0.22},                 // vastus medialis
                  {0.45, kBack, 0.30, 0.6, 0.10},                       // hamstrings
                  {0.15, kPi, 0.18, 0.5, 0.08},                         // adductors
                  {0.12, 0.0, 0.20, 0.6, 0.10 * fem}},                  // the hip's curve
                 2.1, 26, 36);
        }
        {
            const double bK = rKnee * 0.92;
            B.ellipsoid(knee, kn, {bK * side, 0, 0}, {0, bK * 1.15, 0}, {0, 0, bK});
            B.ellipsoid(knee, kn + Vec3{0, 0.10 * bK, 0.78 * bK}, {0.62 * bK * side, 0, 0}, {0, 0.75 * bK, 0}, {0, 0, 0.42 * bK});
        }
        {
            const Vec3 a = toward(kn, an, 0.55 * rKnee), c = toward(an, kn, 0.95 * rAnkle);
            part(knee, a, c, out,
                 round_prof({{0.0, rShin * 0.92}, {0.25, rShin * 0.96}, {0.62, rShin * 0.66}, {1.0, rAnkle * 1.2}}, 0.92),
                 {{0.24, kBack + 0.42, 0.15, 0.45, 0.36},               // calf, two heads
                  {0.28, kBack - 0.42, 0.15, 0.45, 0.28},
                  {0.52, kBack, 0.20, 0.7, 0.12},                       // soleus
                  {0.40, kFront, 0.45, 0.25, -0.04}},                   // the shin's flat
                 2.1, 24, 32);
        }
        const double bA = rAnkle * 0.95;
        B.sphere(ankle, an, bA);
        // Foot: a smooth shoe-like form, flat soled, heel to the ball on the
        // ankle and the toe piece on the toe joint.
        {
            const double f = foot, a = an.y, ballZ = to.z;
            const Vec3 o{an.x, 0, 0};
            const double w = 0.15 * f * legK;
            const std::vector<Row> heel = {
                {-0.16 * f, 0, 0.45 * a, 0.25 * a},
                {-0.145 * f, 0.62 * w, 0.80 * a, 0.0},
                {-0.09 * f, 0.78 * w, 1.05 * a, 0.0},
                {0.10 * f, 0.88 * w, 1.10 * a, 0.0},
                {ballZ - 0.05 * f, 1.00 * w, 0.68 * a, 0.0},
                {ballZ, 1.00 * w, 0.58 * a, 0.0},
                {ballZ + 0.004 * f, 0, 0.36 * a, 0.1 * a},
            };
            B.loft(ankle, heel, 2.6, 18, o, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {}, 28);
            const double T = 0.85 * f;
            auto Z = [&](double k) { return ballZ + (T - ballZ) * k; };
            const std::vector<Row> tip = {
                {ballZ - 0.004 * f, 0, 0.36 * a, 0.1 * a},
                {Z(0.00), 0.97 * w, 0.56 * a, 0.0},
                {Z(0.40), 0.90 * w, 0.44 * a, 0.0},
                {Z(0.78), 0.72 * w, 0.32 * a, 0.0},
                {Z(0.94), 0.45 * w, 0.22 * a, 0.0},
                {T, 0, 0.12 * a, 0.05 * a},
            };
            B.loft(toe, tip, 2.6, 12, o, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {}, 28);
        }
    }
    return m;
}

}  // namespace
}  // namespace mannequin

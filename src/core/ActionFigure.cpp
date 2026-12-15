#include "core/FigureData.hpp"
#include "core/Mesh.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <vector>

// The action figure: the MakeHuman base mesh (CC0), one quad mesh with a male
// and a female shape, skinned to our joints. It is fitted to the skeleton by
// moving each vertex with the joints it is weighted to: along each bone the
// move blends from the joint's own move to its child's, so a longer bone
// stretches the part evenly. The head and the feet are scaled whole about
// their joints, so a figure of 8 heads gets a smaller head, not a longer one.
namespace mannequin {
namespace {

namespace fd = figure_data;

std::vector<std::uint8_t> base64(const char* s) {
    auto val = [](char c) -> int {
        if (c >= 'A' && c <= 'Z') return c - 'A';
        if (c >= 'a' && c <= 'z') return c - 'a' + 26;
        if (c >= '0' && c <= '9') return c - '0' + 52;
        if (c == '+') return 62;
        if (c == '/') return 63;
        return -1;
    };
    std::vector<std::uint8_t> out;
    out.reserve(std::strlen(s) * 3 / 4);
    unsigned acc = 0;
    int bits = 0;
    for (; *s; ++s) {
        const int v = val(*s);
        if (v < 0) continue;   // padding
        acc = (acc << 6) | unsigned(v);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out.push_back(std::uint8_t((acc >> bits) & 0xff));
        }
    }
    return out;
}

// The baked data, decoded once.
struct Source {
    std::vector<std::array<std::uint32_t, 4>> quads;
    std::vector<std::array<int, 4>> joints;
    std::vector<std::array<double, 4>> weights;
    std::vector<Vec3> male, female;
};

const Source& source() {
    static const Source s = [] {
        Source r;
        const auto q = base64(fd::kQuads), j = base64(fd::kJoints), w = base64(fd::kWeights);
        const auto pm = base64(fd::kMalePositions), pf = base64(fd::kFemalePositions);
        auto u16 = [](const std::vector<std::uint8_t>& b, std::size_t i) { return std::uint32_t(b[2 * i] | (b[2 * i + 1] << 8)); };
        auto i16 = [](const std::vector<std::uint8_t>& b, std::size_t i) {
            return double(std::int16_t(std::uint16_t(b[2 * i] | (b[2 * i + 1] << 8))));
        };
        r.quads.resize(fd::kQuadCount);
        for (int k = 0; k < fd::kQuadCount; ++k)
            for (int c = 0; c < 4; ++c) r.quads[k][c] = u16(q, 4 * k + c);
        r.joints.resize(fd::kVertexCount);
        r.weights.resize(fd::kVertexCount);
        r.male.resize(fd::kVertexCount);
        r.female.resize(fd::kVertexCount);
        for (int v = 0; v < fd::kVertexCount; ++v) {
            for (int c = 0; c < 4; ++c) {
                r.joints[v][c] = j[4 * v + c];
                r.weights[v][c] = w[4 * v + c] / 255.0;
            }
            r.male[v] = Vec3{i16(pm, 3 * v), i16(pm, 3 * v + 1), i16(pm, 3 * v + 2)} * fd::kUnit;
            r.female[v] = Vec3{i16(pf, 3 * v), i16(pf, 3 * v + 1), i16(pf, 3 * v + 2)} * fd::kUnit;
        }
        return r;
    }();
    return s;
}

int ji(J j) { return static_cast<int>(j); }

// The source landmarks for a build between the woman (0) and the man (1),
// scaled to `stature` metres.
struct Marks {
    std::array<Vec3, kJointCount> joint;
    double crown, chin, fingertip, toe_tip, heel;
};

Marks blend_marks(double t, double stature) {
    const fd::Landmarks &f = fd::kFemaleLandmarks, &m = fd::kMaleLandmarks;
    auto mix = [&](double a, double b) { return stature * (a + (b - a) * t); };
    Marks r;
    for (int j = 0; j < kJointCount; ++j)
        r.joint[j] = {mix(f.joint[j][0], m.joint[j][0]), mix(f.joint[j][1], m.joint[j][1]), mix(f.joint[j][2], m.joint[j][2])};
    r.crown = mix(f.crown, m.crown);
    r.chin = mix(f.chin, m.chin);
    r.fingertip = mix(f.fingertip, m.fingertip);
    r.toe_tip = mix(f.toe_tip, m.toe_tip);
    r.heel = mix(f.heel, m.heel);
    return r;
}

// How the part on joint j moves: along a bone (from j to the next landmark),
// or as a whole scaled about j (head, feet).
struct Fit {
    enum Kind { Bone, Scaled } kind = Bone;
    Vec3 a_src, b_src, a_dst, b_dst;   // Bone: the bone's ends, before and after
    Vec3 centre_src, centre_dst;        // Scaled
    double scale = 1;
    Vec3 move(const Vec3& p) const {
        if (kind == Scaled) return centre_dst + (p - centre_src) * scale;
        const Vec3 d = b_src - a_src;
        const double len2 = dot(d, d);
        const double t = len2 > 0 ? std::clamp(dot(p - a_src, d) / len2, 0.0, 1.0) : 0.0;
        return p + (a_dst - a_src) * (1 - t) + (b_dst - b_src) * t;
    }
    // The closest point on the fitted bone (for girth).
    Vec3 axis_point(const Vec3& p) const {
        if (kind == Scaled) return centre_dst;
        const Vec3 d = b_dst - a_dst;
        const double len2 = dot(d, d);
        const double t = len2 > 0 ? std::clamp(dot(p - a_dst, d) / len2, 0.0, 1.0) : 0.0;
        return a_dst + d * t;
    }
};

}  // namespace

Mesh build_action_figure_mesh(const Skeleton& s, const BodyParams& b) {
    const Source& src = source();
    const Landmarks& L = s.landmarks;
    const double build = std::clamp(b.build, 0.0, 1.0);
    const Marks M = blend_marks(build, L.crown);
    auto dst = [&](J j) { return s.rest_world(j); };
    auto from = [&](J j) { return M.joint[ji(j)]; };

    // ── Each joint's fit. ──
    std::array<Fit, kJointCount> fit{};
    auto bone = [&](J j, Vec3 a0, Vec3 b0, Vec3 a1, Vec3 b1) {
        Fit& f = fit[ji(j)];
        f.kind = Fit::Bone;
        f.a_src = a0, f.b_src = b0, f.a_dst = a1, f.b_dst = b1;
    };
    auto chain = [&](J j, J next) { bone(j, from(j), from(next), dst(j), dst(next)); };
    chain(J::Pelvis, J::Abdomen);
    chain(J::Abdomen, J::Chest);
    chain(J::Chest, J::Neck);
    chain(J::Neck, J::Head);
    {   // The head, scaled about the skull pivot to the figure's head height
        // (the pivot sits a fifth of a head above the chin in both).
        Fit& f = fit[ji(J::Head)];
        f.kind = Fit::Scaled;
        f.centre_src = from(J::Head);
        f.centre_dst = dst(J::Head);
        f.scale = (L.crown - f.centre_dst.y) / (M.crown - f.centre_src.y);   // crown onto crown
    }
    const double foot_scale = L.foot_length / (M.toe_tip - M.heel);
    for (int side : {+1, -1}) {
        const bool l = side > 0;
        const J clav = l ? J::ClavicleL : J::ClavicleR, sh = l ? J::ShoulderL : J::ShoulderR;
        const J el = l ? J::ElbowL : J::ElbowR, wr = l ? J::WristL : J::WristR, th = l ? J::ThumbL : J::ThumbR;
        const J hip = l ? J::HipL : J::HipR, kn = l ? J::KneeL : J::KneeR, an = l ? J::AnkleL : J::AnkleR;
        const J toe = l ? J::ToeL : J::ToeR;
        chain(clav, sh);
        chain(sh, el);
        chain(el, wr);
        // The hand runs from the wrist to the fingertips; the thumb rides along it.
        const Vec3 tip0{from(wr).x, M.fingertip, from(wr).z}, tip1{dst(wr).x, L.fingertip, dst(wr).z};
        bone(wr, from(wr), tip0, dst(wr), tip1);
        bone(th, from(wr), tip0, dst(wr), tip1);
        chain(hip, kn);
        chain(kn, an);
        // The foot, scaled whole about the ankle to the figure's foot length.
        for (J j : {an, toe}) {
            Fit& f = fit[ji(j)];
            f.kind = Fit::Scaled;
            f.centre_src = from(an);
            f.centre_dst = dst(an);
            f.scale = foot_scale;
        }
    }

    // Girth: `mass` 0.4 is the figure as modelled, at 7.5 heads.
    const double girth = (0.85 + 0.4 * std::clamp(b.mass, 0.0, 1.0)) / (0.85 + 0.4 * 0.4) * figure_width_factor(b);
    const double ankle_src = from(J::AnkleL).y, ankle_dst = dst(J::AnkleL).y;

    const int nv = fd::kVertexCount;
    std::vector<Vec3> pos(nv);
    for (int v = 0; v < nv; ++v) {
        const Vec3 p = (src.female[v] + (src.male[v] - src.female[v]) * build) * L.crown;
        Vec3 q{};
        for (int k = 0; k < MeshVertex::kInfluences; ++k) {
            const double w = src.weights[v][k];
            if (w > 0) q = q + fit[src.joints[v][k]].move(p) * w;
        }
        if (girth != 1) {
            Vec3 g{};
            for (int k = 0; k < MeshVertex::kInfluences; ++k) {
                const double w = src.weights[v][k];
                if (w == 0) continue;
                const int j = src.joints[v][k];
                const Vec3 c = fit[j].kind == Fit::Scaled ? q : fit[j].axis_point(q);   // head and feet keep their size
                g = g + (c + (q - c) * girth) * w;
            }
            q = g;
        }
        // Below the ankle the foot keeps its sole on the floor.
        if (p.y < ankle_src) q.y = p.y * ankle_dst / ankle_src;
        pos[v] = q;
    }

    // ── Normals (area-weighted), and the quads' winding. ──
    double vol = 0;
    for (const auto& f : src.quads)
        for (int t : {1, 2}) vol += dot(pos[f[0]], cross(pos[f[t]], pos[f[t + 1]]));
    const bool flip = vol < 0;
    std::vector<Vec3> nrm(nv);
    for (const auto& f : src.quads) {
        const Vec3 n = cross(pos[f[2]] - pos[f[0]], pos[f[3]] - pos[f[1]]) * (flip ? -1.0 : 1.0);
        for (int c = 0; c < 4; ++c) nrm[f[c]] = nrm[f[c]] + n;
    }
    for (Vec3& n : nrm) n = normalize(n);

    // ── Parts: each quad goes to the joint that carries most of it, so boxes
    // and picking work by joint; vertices on a border are repeated in both. ──
    std::vector<int> quad_joint(src.quads.size());
    for (std::size_t k = 0; k < src.quads.size(); ++k) {
        std::array<double, kJointCount> sum{};
        for (int c = 0; c < 4; ++c)
            for (int i = 0; i < MeshVertex::kInfluences; ++i)
                sum[src.joints[src.quads[k][c]][i]] += src.weights[src.quads[k][c]][i];
        quad_joint[k] = int(std::max_element(sum.begin(), sum.end()) - sum.begin());
    }
    Mesh m;
    for (int j = 0; j < kJointCount; ++j) {
        const auto first_i = static_cast<std::uint32_t>(m.indices.size());
        const auto first_v = static_cast<std::uint32_t>(m.vertices.size());
        std::map<std::uint32_t, std::uint32_t> local;
        auto vert = [&](std::uint32_t v) {
            auto [it, fresh] = local.try_emplace(v, static_cast<std::uint32_t>(m.vertices.size()));
            if (fresh) {
                MeshVertex mv;
                mv.position = pos[v];
                mv.normal = nrm[v];
                for (int i = 0; i < MeshVertex::kInfluences; ++i) {
                    mv.joint[i] = src.joints[v][i];
                    mv.weight[i] = src.weights[v][i];
                }
                mv.pick = j;
                m.vertices.push_back(mv);
            }
            return it->second;
        };
        for (std::size_t k = 0; k < src.quads.size(); ++k) {
            if (quad_joint[k] != j) continue;
            const auto& f = src.quads[k];
            const std::uint32_t a = vert(f[0]), b1 = vert(f[1]), c = vert(f[2]), d = vert(f[3]);
            if (flip) m.indices.insert(m.indices.end(), {a, c, b1, a, d, c});
            else m.indices.insert(m.indices.end(), {a, b1, c, a, c, d});
        }
        if (m.indices.size() == first_i) continue;
        m.parts.push_back({J(j), J(j), first_i, static_cast<std::uint32_t>(m.indices.size()) - first_i, first_v,
                           static_cast<std::uint32_t>(m.vertices.size()) - first_v});
    }
    return m;
}

}  // namespace mannequin

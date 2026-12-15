#!/usr/bin/env python3
"""Bake the action figure's body from the MakeHuman base mesh.

Writes src/core/FigureData.cpp: one quad mesh (13380 vertices), a male and a
female shape for it, skin weights onto Mannequin's 23 joints, and the source
landmarks Mesh.cpp fits the shapes to the skeleton with. The app never runs
this; it is here so the data can be rebuilt. Needs Python 3 and numpy.

Sources (both CC0 1.0, MakeHuman Team, makehumancommunity.org; the 2020
license clarification puts the base mesh and targets under CC0):
  --mesh     human_full_size.json  base mesh + default-skeleton weights, as
             three.js JSON (npm package makehuman-data 0.0.2,
             public/data/models/human_full_size.json)
  --targets  targets.npz           MakeHuman's morph targets (PyPI makehuman
             1.3.2, makehuman/data/targets.npz)

  python3 tools/make_figure_data.py --mesh human_full_size.json \
      --targets targets.npz --out src/core/FigureData.cpp
"""
import argparse
import base64
import json

import numpy as np

# Mannequin's joints, in J order (include/core/Skeleton.hpp).
JOINTS = ["Pelvis", "Abdomen", "Chest", "Neck", "Head",
          "ClavicleL", "ShoulderL", "ElbowL", "WristL", "ThumbL",
          "ClavicleR", "ShoulderR", "ElbowR", "WristR", "ThumbR",
          "HipL", "KneeL", "AnkleL", "ToeL",
          "HipR", "KneeR", "AnkleR", "ToeR"]
JI = {n: i for i, n in enumerate(JOINTS)}
def _mirror(n):
    if n.endswith("L") and n[:-1] + "R" in JI: return JI[n[:-1] + "R"]
    if n.endswith("R") and n[:-1] + "L" in JI: return JI[n[:-1] + "L"]
    return JI[n]
MIRROR = [_mirror(n) for n in JOINTS]

# Skeleton.cpp's adult ratios (fractions of stature), for the torso landmarks.
K_CHIN0 = 1.0 - 1.0 / 7.5
K = dict(neck=0.835, shoulder=0.818, clavicle=0.810, chest=0.720, abdomen=0.610, hip=0.520)

# The shape: MakeHuman macro settings (young adult, ideal proportions).
# Each shape blends MakeHuman's (muscle, weight) corner targets: a fit man,
# a slim woman. `drop`: how far the shoulder girdle comes down, in degrees,
# from MakeHuman's A pose to arms hanging (tuned against Loomis's widths).
SHAPES = {
    "male":   dict(sex="male",   drop=10.0, mix={("averagemuscle", "averageweight"): 0.5, ("maxmuscle", "averageweight"): 0.5}),
    "female": dict(sex="female", drop=6.0, mix={("averagemuscle", "averageweight"): 0.3, ("averagemuscle", "minweight"): 0.7}),
}

def load_mesh(path):
    d = json.load(open(path))
    V = np.array(d["vertices"], dtype=np.float64).reshape(-1, 3)
    F, faces, mats, i = d["faces"], [], [], 0
    nuv = len(d["uvs"])
    while i < len(F):
        t = F[i]; i += 1
        n = 4 if t & 1 else 3
        vs = F[i:i + n]; i += n
        m = 0
        if t & 2: m = F[i]; i += 1
        if t & 4: i += nuv
        if t & 8: i += n * nuv
        if t & 16: i += 1
        if t & 32: i += n
        if t & 64: i += 1
        if t & 128: i += n
        faces.append(vs if n == 4 else vs + [vs[2]]); mats.append(m)
    bones = [b["name"].replace("____head", "") for b in d["bones"]]
    par = [b["parent"] for b in d["bones"]]
    pos = np.array([b["pos"] for b in d["bones"]], dtype=np.float64)
    W = np.zeros_like(pos)
    for k in range(len(pos)):
        W[k] = pos[k] + (W[par[k]] if par[k] >= 0 else 0)
    return dict(V=V, faces=np.array(faces), mats=np.array(mats),
                matnames=[m["DbgName"] for m in d["materials"]],
                si=np.array(d["skinIndices"]).reshape(-1, 4), sw=np.array(d["skinWeights"], dtype=np.float64).reshape(-1, 4),
                bones=bones, bonepos=W)


def morph(base, Z, sex, mix):
    V = base.copy()
    def add(name, w):
        i = Z["targets/" + name + ".index"].astype(np.int64)
        v = Z["targets/" + name + ".vector"].astype(np.float64) * 1e-3
        V[i] += w * v
    for race in ("african", "asian", "caucasian"):
        add(f"macrodetails/{race}-{sex}-young", 1 / 3)
    for (mn, wn), w in mix.items():
        add(f"macrodetails/universal-{sex}-young-{mn}-{wn}", w)
        add(f"macrodetails/proportions/{sex}-young-{mn}-{wn}-idealproportions", w)
    return V


# How the shoulder turns with the arm while posing: from this far before the
# joint to this far along the upper arm (fractions of its length).
RAMP = (-0.5, 0.8)


def rot_about(axis, ang):
    a = axis / np.linalg.norm(axis)
    Kx = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * Kx + (1 - np.cos(ang)) * Kx @ Kx


def swing(V, pivot, frm, to, w):
    """Turn points about pivot by the rotation taking direction frm to to,
    each by its weight's share of the angle (no LBS collapse at the joint)."""
    f, t = frm / np.linalg.norm(frm), to / np.linalg.norm(to)
    axis = np.cross(f, t)
    ang = np.arctan2(np.linalg.norm(axis), np.dot(f, t))
    if ang < 1e-9:
        return V
    out = V.copy()
    for k in np.nonzero(w > 1e-6)[0]:
        out[k] = pivot + rot_about(axis, ang * w[k]) @ (V[k] - pivot)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mesh", required=True)
    ap.add_argument("--targets", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    M = load_mesh(a.mesh)
    Z = np.load(a.targets, allow_pickle=False)
    body = M["faces"][M["mats"] == M["matnames"].index("body")]
    nb = int(body.max()) + 1
    assert np.array_equal(np.unique(body), np.arange(nb)), "body vertices are not first"

    # ── Skin weights: MakeHuman's bones summed onto our joints. ──
    # The spine and neck bones are shared between our torso joints by how
    # much of each bone lies in each joint's span (measured on the base mesh).
    V0 = M["V"]
    def helper(V, name):
        k = M["matnames"].index(name)
        return V[np.unique(M["faces"][M["mats"] == k])].mean(0)
    off = helper(V0, "joint-l-shoulder") - M["bonepos"][M["bones"].index("upperarm01.L")]
    bonehead = M["bonepos"] + off

    def landmarks(V):
        """Our joints' rest positions in the MakeHuman figure, by Skeleton.cpp's rules."""
        b = V[:nb]
        crown, sole = b[:, 1].max(), b[:, 1].min()
        J = np.zeros((len(JOINTS), 3))
        for s, sx in (("L", 1), ("R", -1)):
            l = s.lower()
            J[JI["Shoulder" + s]] = helper(V, f"joint-{l}-shoulder")
            J[JI["Elbow" + s]] = helper(V, f"joint-{l}-elbow")
            J[JI["Wrist" + s]] = helper(V, f"joint-{l}-hand")
            J[JI["Thumb" + s]] = helper(V, f"joint-{l}-finger-1-1")
            J[JI["Hip" + s]] = helper(V, f"joint-{l}-upper-leg")
            J[JI["Knee" + s]] = helper(V, f"joint-{l}-knee")
            J[JI["Ankle" + s]] = helper(V, f"joint-{l}-ankle")
            J[JI["Toe" + s]] = np.mean([helper(V, f"joint-{l}-toe-{t}-1") for t in range(1, 6)], 0)
        return J, crown, sole

    def navel_of(V, lo, hi):
        """The navel: the deepest dimple on the front centre line between lo and hi."""
        b = V[:nb]
        m = (np.abs(b[:, 0]) < 1e-4) & (b[:, 2] > 0) & (b[:, 1] > lo) & (b[:, 1] < hi)
        y, z = b[m, 1], b[m, 2]
        span = 0.03 * (b[:, 1].max() - b[:, 1].min())
        depth = np.full(len(y), -1e9)
        for i in range(len(y)):
            below = z[(y < y[i]) & (y > y[i] - span)]
            above = z[(y > y[i]) & (y < y[i] + span)]
            if len(below) and len(above):
                depth[i] = min(below.max(), above.max()) - z[i]
        return y[np.argmax(depth)]

    def crotch_of(V, J):
        b = V[:nb]
        m = (np.abs(b[:, 0]) < 1e-4) & (b[:, 1] > J[JI["KneeL"], 1])
        return b[m, 1].min()

    def torso(J, chin, crown, sole, V=None):
        """Pelvis..head and the clavicles from the hip joints and the chin, as
        Skeleton.cpp does; the abdomen joint at the navel when V is given."""
        S = crown - sole
        C = chin - sole
        H = S - C
        scale = C / K_CHIN0
        hipY = 0.5 * (J[JI["HipL"], 1] + J[JI["HipR"], 1]) - sole + 0.03 * scale
        f = lambda r: hipY + (r - K["hip"]) / (K_CHIN0 - K["hip"]) * (C - hipY)
        sh = f(K["shoulder"])
        neckY = C - min(C - f(K["neck"]), 0.9 * (C - sh))
        for n, y in (("Pelvis", hipY), ("Abdomen", f(K["abdomen"])), ("Chest", f(K["chest"])),
                     ("Neck", neckY), ("Head", C + 0.2 * H)):
            J[JI[n]] = (0, y + sole, 0)
        for s, sx in (("L", 1), ("R", -1)):
            J[JI["Clavicle" + s]] = (sx * 0.02 * scale, f(K["clavicle"]) + sole, 0.02 * scale)
        if V is not None:
            J[JI["Abdomen"], 1] = navel_of(V, J[JI["Pelvis"], 1], J[JI["Chest"], 1])
        return J

    # The chin: the lowest point of the jaw on the centre line, in front.
    si, sw = M["si"], M["sw"]
    bn = M["bones"]
    jawbones = np.array([n in ("jaw", "head") or n.startswith(("oris", "special0", "levator", "risorius", "tongue"))
                         for n in bn])
    def chin_of(V):
        b = V[:nb]
        jw = (sw[:nb] * jawbones[si[:nb]]).sum(1)
        neck = helper(V, "joint-neck")
        m = (np.abs(b[:, 0]) < 1e-4) & (jw > 0.6) & (b[:, 2] > neck[2] + 0.4) & (b[:, 1] > neck[1])
        return b[m, 1].min()

    def spans(J):
        order = ["Pelvis", "Abdomen", "Chest", "Neck", "Head"]
        ys = [J[JI[n], 1] for n in order]
        return [(n, ys[k], ys[k + 1] if k + 1 < len(ys) else 1e9) for k, n in enumerate(order)]

    J0, crown0, sole0 = landmarks(V0)
    J0 = torso(J0, chin_of(V0), crown0, sole0)
    spine_chain = ["root", "spine05", "spine04", "spine03", "spine02", "spine01", "neck01", "neck02", "neck03", "head"]
    child = {b: spine_chain[k + 1] for k, b in enumerate(spine_chain[:-1])}

    def bone_to_joints(name):
        side = name[-1] if name[-2:] in (".L", ".R") else ""
        base = name[:-2] if side else name
        if base in child or base == "head":
            if base == "head":
                return {JI["Head"]: 1.0}
            y0 = bonehead[bn.index(name), 1]
            y1 = bonehead[bn.index(child[base]), 1]
            lo, hi = min(y0, y1), max(y0, y1)
            out = {}
            for n, a, b in spans(J0):
                a = -1e9 if n == "Pelvis" else a
                ov = max(0.0, min(hi, b) - max(lo, a))
                if ov > 0: out[JI[n]] = out.get(JI[n], 0) + ov / max(hi - lo, 1e-9)
            return out
        if not side:
            return {JI["Head"]: 1.0}           # face, jaw, tongue, eyes
        s = side
        if base == "breast": return {JI["Chest"]: 1.0}
        if base == "pelvis": return {JI["Pelvis"]: 1.0}
        if base == "clavicle": return {JI["Clavicle" + s]: 1.0}
        if base == "shoulder01": return {JI["Clavicle" + s]: 0.5, JI["Shoulder" + s]: 0.5}
        if base.startswith("upperarm"): return {JI["Shoulder" + s]: 1.0}
        if base.startswith("lowerarm"): return {JI["Elbow" + s]: 1.0}
        if base.startswith(("finger1", "metacarpal1")): return {JI["Thumb" + s]: 1.0}
        if base.startswith(("wrist", "finger", "metacarpal")): return {JI["Wrist" + s]: 1.0}
        if base.startswith("upperleg"): return {JI["Hip" + s]: 1.0}
        if base.startswith("lowerleg"): return {JI["Knee" + s]: 1.0}
        if base == "foot": return {JI["Ankle" + s]: 1.0}
        if base.startswith("toe"): return {JI["Toe" + s]: 1.0}
        return {JI["Head"]: 1.0}           # facial muscles (levator, oculi, ...)

    maps = [bone_to_joints(n) for n in bn]
    WJ = np.zeros((len(V0), len(JOINTS)))
    for k in range(4):
        for v in range(len(V0)):
            w = sw[v, k]
            if w > 0:
                for j, f in maps[si[v, k]].items():
                    WJ[v, j] += w * f
    WJ /= WJ.sum(1, keepdims=True)

    # Mirror pairs: the base mesh is exactly symmetric.
    key = {tuple(np.round(p, 5)): i for i, p in enumerate(V0[:nb])}
    pair = np.array([key[tuple(np.round(p * [-1, 1, 1], 5))] for p in V0[:nb]])
    Wb = WJ[:nb]
    Wb = 0.5 * (Wb + Wb[pair][:, MIRROR])

    # Up to four joints per vertex, in mirror-matched order.
    centre = pair == np.arange(nb)
    lr = np.array([MIRROR[i] != i for i in range(len(JOINTS))])
    idx = np.zeros((nb, 4), dtype=np.int64)
    wt = np.zeros((nb, 4))
    for v in range(nb):
        if v < pair[v]:
            continue
        w = Wb[v].copy()
        if centre[v]:
            w[lr] = 0      # the centre line follows the centre joints only
        order = np.argsort(-w, kind="stable")[:4]
        ww = w[order]
        ww = np.where(ww >= 0.02 * ww[0], ww, 0)
        idx[v], wt[v] = order, ww / ww.sum()
        if not centre[v]:
            idx[pair[v]], wt[pair[v]] = [MIRROR[j] for j in order], wt[v]
    q = np.round(wt * 255).astype(np.int64)
    q[:, 0] += 255 - q.sum(1)          # bytes summing to 255; the first is the largest
    for v in range(nb):
        for k in range(4):
            if q[v, k] == 0: idx[v, k] = idx[v, 0]

    # ── The two shapes, in the rest pose: arms hanging, palms in, legs straight down. ──
    # MakeHuman's own weights for whole limbs, to pose the figure with.
    def raw(prefixes, side):
        m = np.array([n.endswith("." + side) and n.startswith(prefixes) for n in bn])
        return (sw * m[si]).sum(1)

    def seam(V, w):
        """The middle of the band where a limb's weight crosses one half: its joint."""
        ring = (w > 0.35) & (w < 0.65)
        ring[nb:] = False
        return V[ring].mean(0)

    # Neighbours on the body, for relaxing it.
    nbr = [set() for _ in range(nb)]
    for f in body:
        for k in range(4):
            nbr[f[k]].update((f[(k + 1) % 4], f[(k + 3) % 4]))
    nbr_i = np.repeat(np.arange(nb), [len(n) for n in nbr])
    nbr_j = np.array([j for n in nbr for j in sorted(n)])
    deg = np.array([len(n) for n in nbr], dtype=np.float64)

    def relax(P, m, iterations):
        m = m[:, None]
        for _ in range(iterations):
            for f in (0.5, -0.53):
                avg = np.zeros_like(P)
                np.add.at(avg, nbr_i, P[nbr_j])
                P = P + f * m * (avg / deg[:, None] - P)
        return P

    def shape(V, drop):
        down = np.array([0.0, -1.0, 0.0])
        arm_bones = ("upperarm", "lowerarm", "wrist", "finger", "metacarpal")
        for s in ("L", "R"):
            # With the arms down the shoulder girdle drops (`drop` degrees): turn the collarbone,
            # shoulder and arm down about the breastbone end of the collarbone,
            # more toward the shoulder, so the trapezius slopes instead of shrugging.
            J, _, _ = landmarks(V)
            sc = helper(V, f"joint-{s.lower()}-clavicle")
            sh = J[JI["Shoulder" + s]]
            w = raw(("clavicle", "shoulder01") + arm_bones, s)
            t = np.clip(((V - sc) @ (sh - sc)) / np.dot(sh - sc, sh - sc), 0, 1)
            w = np.clip(w / 0.5, 0, 1) * t * t * (3 - 2 * t)
            sx = 1 if s == "L" else -1
            d = sh - sc
            V = swing(V, sc, d, rot_about(np.array([0, 0, 1.0]), -sx * np.radians(drop)) @ d, w)
            # The arm hangs straight down from the shoulder, the forearm from the elbow.
            # Only the part of the shoulder past the joint turns with the arm,
            # rising along the arm, so the top of the shoulder stays put.
            w = raw(arm_bones, s)
            J, _, _ = landmarks(V)
            sh = seam(V, w)
            d = J[JI["Elbow" + s]] - sh
            u = d / np.linalg.norm(d)
            t = np.clip(((V - sh) @ u / np.linalg.norm(d) - RAMP[0]) / (RAMP[1] - RAMP[0]), 0, 1)
            w = np.clip(w / 0.5, 0, 1) * t * t * (3 - 2 * t)
            V = swing(V, sh, d, down, w)
            w = raw(arm_bones[1:], s)
            J, _, _ = landmarks(V)
            el = J[JI["Elbow" + s]]
            V = swing(V, el, J[JI["Wrist" + s]] - el, down, w)
            # The leg straight under the hip, seen from the front.
            w = raw(("upperleg", "lowerleg", "foot", "toe"), s)
            J, _, _ = landmarks(V)
            hp = seam(V, w)
            d = J[JI["Ankle" + s]] - hp
            V = swing(V, hp, np.array([d[0], d[1], 0]), down, w)
        # Lowering the arms creases the top of the shoulder; relax the skin
        # where the arm's weight blends into the body (Taubin smoothing, which
        # keeps the volume).
        V = V.copy()
        for side in ("L", "R"):
            w = raw(arm_bones, side)[:nb]
            V[:nb] = relax(V[:nb], np.clip(4 * w * (1 - w), 0, 1), 12)
        b = V[:nb]
        b = 0.5 * (b + b[pair] * [-1, 1, 1])                     # exactly symmetric
        J, crown, sole = landmarks(V)
        J = 0.5 * (J + J[MIRROR] * [-1, 1, 1])
        chin = chin_of(V)
        J = torso(J, chin, crown, sole, V)
        crotch = crotch_of(V, J)
        S = crown - sole
        shift = np.array([0, sole, 0])
        b = (b - shift) / S
        J = (J - shift) / S
        hand = (wt[:, 0] > 0) & np.isin(idx[:, 0], [JI["WristL"], JI["WristR"]])
        toes = np.isin(idx[:, 0], [JI["ToeL"]])
        marks = dict(crown=1.0, chin=(chin - sole) / S, crotch=(crotch - sole) / S,
                     fingertip=b[hand, 1].min(), toe_tip=b[toes, 2].max(), heel=b[np.isin(idx[:, 0], [JI["AnkleL"]]), 2].min())
        return b, J, marks

    shapes = {}
    for name, p in SHAPES.items():
        shapes[name] = shape(morph(V0, Z, p["sex"], p["mix"]), p["drop"])

    # ── Emit. ──
    Q = 30000.0      # positions in units of stature / 30000
    def b64(arr):
        s = base64.b64encode(np.ascontiguousarray(arr).tobytes()).decode()
        return "\n".join('    "' + s[k:k + 96] + '"' for k in range(0, len(s), 96))
    quads = body.astype("<u2")
    out = []
    out.append("// Generated by tools/make_figure_data.py -- do not edit.\n"
               "// The MakeHuman base mesh and targets, CC0 1.0 (MakeHuman Team,\n"
               "// makehumancommunity.org): shapes for a young adult man and woman with\n"
               "// ideal proportions, posed arms down, skin-weighted to Mannequin's joints.\n"
               '#include "core/FigureData.hpp"\n\nnamespace mannequin::figure_data {\n')
    out.append(f"const int kVertexCount = {nb};\nconst int kQuadCount = {len(body)};\nconst double kUnit = 1.0 / {Q:.0f};\n")
    out.append("// Little-endian blobs, base64: quads (uint16 x4), joints (uint8 x4), weights (uint8 x4,\n"
               "// summing to 255), and per shape positions (int16 x3, stature = kUnit^-1).\n")
    out.append("const char* const kQuads =\n" + b64(quads) + ";\n")
    out.append("const char* const kJoints =\n" + b64(idx.astype("u1")) + ";\n")
    out.append("const char* const kWeights =\n" + b64(q.astype("u1")) + ";\n")
    for name, (b, J, marks) in shapes.items():
        P = np.round(b * Q).astype("<i2")
        out.append(f"const char* const k{name.capitalize()}Positions =\n" + b64(P) + ";\n")
        out.append(f"const Landmarks k{name.capitalize()}Landmarks = {{\n    {{")
        out.append(", ".join("{%.6f, %.6f, %.6f}" % tuple(j) for j in J))
        out.append("},\n    " + ", ".join("%.6f" % marks[k] for k in ("crown", "chin", "crotch", "fingertip", "toe_tip", "heel")) + "};\n")
    out.append("\n}  // namespace mannequin::figure_data\n")
    open(a.out, "w").write("".join(out))
    for name, (b, J, marks) in shapes.items():
        print(name, {k: round(float(v), 4) for k, v in marks.items()}, "heads %.2f" % (1 / (1 - marks["chin"])),
              "navel %.4f" % J[JI["Abdomen"], 1])


if __name__ == "__main__":
    main()

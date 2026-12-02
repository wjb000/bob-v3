"""Leg self-intersection sweep for the legged Bob (rev C): mesh booleans per pose."""
import os, sys, itertools, math
os.environ["BOB_VARIANT"] = "legged"
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1] / "cad"))
import numpy as np, trimesh, cadquery as cq
import legs, actuators as A

def tm(solid):
    vs, fs = solid.tessellate(0.4, 0.4)
    return trimesh.Trimesh([(v.x, v.y, v.z) for v in vs], fs, process=True)

items = []  # (name, link, mesh)
for p in legs.parts():
    items.append((p.name, p.link, tm(p.solid)))
for b in legs.bought():
    if b.link == "lift":
        continue
    items.append((b.name, b.link, tm(b.solid)))
for name, j, s, pa, ch, loc in A.placed():
    if not any(k in j for k in ("hip_", "knee", "ankle_")):
        continue
    items.append((name, pa, tm(loc[0])))
    items.append((name + "_boss", ch, tm(loc[2])))
J = {j.name: j for j in legs.joints()}

def rot(axis, ang, p):
    a = np.array(axis, float); a /= np.linalg.norm(a)
    R = trimesh.transformations.rotation_matrix(ang, a, p)
    return R

def link_T(q):
    T = {"base": np.eye(4)}
    for side in "lr":
        for jn in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll"):
            j = J[f"{side}_{jn}"]
            T[j.child] = T[j.parent] @ rot(j.axis, q.get(f"{side}_{jn}", 0.0), j.anchor)
    return T

def merged_by_link(T):
    out = {}
    for n, l, m in items:
        mm = m.copy(); mm.apply_transform(T[l])
        out.setdefault(l, []).append((n, mm))
    return out

def hits(q, thresh=40.0):
    T = link_T(q)
    pl = [(n, l, m.copy().apply_transform(T[l]) if False else None) for n, l, m in items]
    meshes = []
    for n, l, m in items:
        mm = m.copy(); mm.apply_transform(T[l]); meshes.append((n, l, mm))
    res = []
    for (n1, l1, a), (n2, l2, b) in itertools.combinations(meshes, 2):
        if l1 == l2:
            continue
        if not trimesh.bounds.contains(np.array([a.bounds[0] - 0.01, a.bounds[1] + 0.01]), [b.bounds.mean(0)]) and (
            (a.bounds[1] < b.bounds[0]).any() or (b.bounds[1] < a.bounds[0]).any()):
            continue
        try:
            v = trimesh.boolean.intersection([a, b], engine="manifold").volume
        except Exception:
            continue
        if v > thresh:
            res.append((round(v), n1, n2))
    return sorted(res, reverse=True)

home = {f"{s}_{k}": v for s in "lr" for k, v in legs.HOME.items()}
base = hits(home)
key = lambda h: (h[1], h[2])
basekeys = {key(h) for h in base}
print("HOME hits:", base)
sweeps = []
L = legs.LIMITS
for jn, vals in (("hip_yaw", L["hip_yaw"]), ("hip_roll", L["hip_roll"]), ("hip_pitch", (-1.6, -1.2, -0.85, -0.5, 0.45, 0.6)),
                 ("knee", (0.6, 1.2, 1.6, 1.75)), ("ankle_pitch", L["ankle_pitch"]), ("ankle_roll", L["ankle_roll"])):
    for v in vals:
        q = dict(home); q[f"l_{jn}"] = v
        sweeps.append((f"l_{jn}={v}", q))
# walk-cycle-ish poses (both legs)
for ph in (0.0, 0.25, 0.5, 0.75):
    a = 2 * math.pi * ph
    q = dict(home)
    q.update({"l_hip_pitch": -0.14 - 0.45 * math.sin(a), "r_hip_pitch": -0.14 + 0.45 * math.sin(a),
              "l_knee": 0.28 + 0.6 * max(0, math.sin(a)), "r_knee": 0.28 + 0.6 * max(0, -math.sin(a)),
              "l_ankle_pitch": -0.14 + 0.25 * math.sin(a), "r_ankle_pitch": -0.14 - 0.25 * math.sin(a),
              "l_hip_roll": 0.03 + 0.08 * math.cos(a), "r_hip_roll": 0.03 - 0.08 * math.cos(a),
              "l_hip_yaw": 0.15 * math.sin(a), "r_hip_yaw": -0.15 * math.sin(a)})
    sweeps.append((f"walk{ph}", q))
# squat and sit poses (both legs; the full -1.6 hip only with the knee bent)
for kn in (1.2, 1.6, 1.75):
    q = dict(home)
    for s_ in "lr":
        q.update({f"{s_}_knee": kn, f"{s_}_ankle_pitch": max(-0.7, -0.45 * kn), f"{s_}_hip_pitch": -(kn - 0.45 * kn) - 0.3})
    sweeps.append((f"squat_knee{kn}", q))
q = dict(home); q.update({"l_hip_pitch": -1.6, "l_knee": 1.6})
sweeps.append(("l_hip-1.6_knee1.6", q))
for nm, q in sweeps:
    h = [x for x in hits(q) if key(x) not in basekeys]
    print(nm, "NEW:" if h else "ok", h[:6])

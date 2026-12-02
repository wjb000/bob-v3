#!/usr/bin/env python3
"""Stand and balance checks for Bob v3 Legged.

    python3 sim/check_legged.py
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
import legs  # noqa: E402

XML = HERE / "bob_v3_legged.xml"
OUT = HERE / "reports" / "check_legged.json"
RATING = {
    # rev D: M at hip yaw / roll, L at hip pitch and knee; ankle = two M drives in parallel (pitch adds, roll conservative)
    "hip_yaw": (12.0, 25.9), "hip_roll": (12.0, 25.9), "hip_pitch": (24.4, 51.8),
    "knee": (24.4, 51.8), "ankle_pitch": (24.0, 51.8), "ankle_roll": (12.0, 25.9),
}
RESULTS = {}


def report(name, ok, **kw):
    RESULTS[name] = dict(ok=bool(ok), **kw)
    extra = "  ".join(f"{k}={v}" for k, v in kw.items() if k not in ("rows", "torques"))
    print(f'{"PASS" if ok else "FAIL"}  {name:8s}  {extra}')


def load():
    return mujoco.MjModel.from_xml_path(str(XML)), mujoco.MjData(mujoco.MjModel.from_xml_path(str(XML)))


def load():
    m = mujoco.MjModel.from_xml_path(str(XML))
    return m, mujoco.MjData(m)


def act(m, name):
    return m.actuator(name).id


def set_stand(m, d, drop=0.008):
    mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qpos[2] += drop
    for s in ("l", "r"):
        for j, v in legs.HOME.items():
            d.ctrl[act(m, f"{s}_{j}")] = v
    mujoco.mj_forward(m, d)


def tilt_deg(d):
    w, x, y, z = d.qpos[3:7]
    r22 = 1 - 2 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, r22))))


def test_stand():
    m, d = load()
    set_stand(m, d)
    for _ in range(int(3.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    z, t = float(d.qpos[2]), tilt_deg(d)
    com = d.subtree_com[m.body("base").id].copy()
    feet = [d.geom_xpos[m.geom(n).id][:2].copy() for n in ("l_foot", "r_foot")]
    off = float(np.linalg.norm(com[:2] - np.mean(feet, axis=0)))
    on_floor = all(d.geom_xpos[m.geom(n).id][2] < 0.04 for n in ("l_foot", "r_foot"))
    ok = t < 8.0 and -0.05 < z < 0.08 and off < 0.08 and on_floor
    report("stand", ok, tilt_deg=round(t, 2), root_z_mm=round(z * 1000, 1),
           com_xy_mm=[round(float(v) * 1000, 1) for v in com[:2]], com_offset_mm=round(off * 1000, 1))


def gravity_tau(m, d):
    d.qvel[:] = 0
    d.qacc[:] = 0
    mujoco.mj_inverse(m, d)
    return {f"{s}_{j}": float(d.qfrc_inverse[m.jnt_dofadr[m.joint(f"{s}_{j}").id]]) for s in "lr" for j in RATING}


def test_torque():
    m, d = load()
    set_stand(m, d)
    for _ in range(int(0.5 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    d.qvel[:] = 0
    stand = gravity_tau(m, d)
    for s in "lr":
        sid, bid = m.site(f"hand_{s}").id, m.site_bodyid[m.site(f"hand_{s}").id]
        d.xfrc_applied[bid, 2] -= 9.81
        d.xfrc_applied[bid, 3:6] += np.cross(d.site_xpos[sid] - d.subtree_com[bid], np.array([0, 0, -9.81]))
    reach = gravity_tau(m, d)
    rows, ok = [], True
    for j, (rated, peak) in RATING.items():
        worst = max(abs(stand[f"{s}_{j}"]) for s in "lr") if False else max(
            [abs(stand[f"{s}_{j}"]) for s in "lr"] + [abs(reach[f"{s}_{j}"]) for s in "lr"])
        rows.append(dict(joint=j, worst_Nm=round(worst, 2), rated_Nm=rated, peak_Nm=peak,
                         of_rated=round(worst / rated, 2), of_peak=round(worst / peak, 2)))
        ok &= worst <= peak * 0.8
        print(f"        {j:12s} {worst:6.2f} N·m  rated {rated:5.1f}  peak {peak:5.1f}"
              f"  {100*worst/rated:5.0f}% of rated  {100*worst/peak:4.0f}% of peak")
    report("torque", ok, payload_kg=1.0, rows=rows, xl_needed=any(r["of_rated"] > 1.25 for r in rows))


def test_balance():
    results, ok = {}, True
    for name, force in (("side", (0.0, 10.0, 0.0)), ("forward", (15.0, 0.0, 0.0))):
        m, d = load()
        set_stand(m, d)
        for _ in range(int(1.0 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        bid = m.body("base").id
        for _ in range(int(0.3 / m.opt.timestep)):
            d.xfrc_applied[bid, :3] = force
            mujoco.mj_step(m, d)
        d.xfrc_applied[bid, :3] = 0
        for _ in range(int(2.0 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        t, z = tilt_deg(d), float(d.qpos[2])
        held = t < 25.0 and z > -0.05
        results[name] = dict(tilt_deg=round(t, 2), root_z_mm=round(z * 1000, 1), held=held)
        ok &= held
    report("balance", ok, **results)



def _inside_poly(p, poly, margin=0.0):
    """2-D point in convex polygon, shrink by margin."""
    c = np.mean(poly, axis=0)
    poly = c + (poly - c) * (1 if margin == 0 else max(0.1, 1 - margin / (np.linalg.norm(poly[0] - c) + 1e-9)))
    # shrink vertices toward centre by `margin` metres
    if margin:
        poly = np.array([c + (v - c) * max(0.0, 1 - margin / (np.linalg.norm(v - c) + 1e-9)) for v in poly])
    signs = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        signs.append((b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0]))
    return all(s >= -1e-9 for s in signs) or all(s <= 1e-9 for s in signs)


def test_com_support():
    m, d = load()
    set_stand(m, d)
    for _ in range(int(2.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    com = d.subtree_com[m.body("base").id][:2].copy()
    pts = []
    for n in ("l_foot", "r_foot"):
        gid = m.geom(n).id
        c = d.geom_xpos[gid][:2]
        # box half-sizes in geom frame; feet are axis-aligned at stand
        sx, sy = m.geom_size[gid][0], m.geom_size[gid][1]
        for dx, dy in ((-sx, -sy), (sx, -sy), (sx, sy), (-sx, sy)):
            pts.append(c + np.array([dx, dy]))
    pts = np.array(pts)
    # convex hull (monotone chain)
    pts_sorted = pts[np.lexsort((pts[:, 1], pts[:, 0]))]
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for x in pts_sorted:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], x) <= 0:
            lower.pop()
        lower.append(x)
    for x in pts_sorted[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], x) <= 0:
            upper.pop()
        upper.append(x)
    hull = np.array(lower[:-1] + upper[:-1])
    inside = _inside_poly(com, hull, margin=0.015)
    off = float(min(np.linalg.norm(com - v) for v in hull))
    report("com_support", inside, com_xy_mm=[round(float(v) * 1000, 1) for v in com],
           margin_mm=15, inside=bool(inside), nearest_edge_mm=round(off * 1000, 1))


def main():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    test_stand(); test_torque(); test_balance(); test_com_support()
    OUT.write_text(json.dumps(RESULTS, indent=2))
    print(f"wrote {OUT}")
    return 0 if all(v.get("ok") for v in RESULTS.values()) else 1


if __name__ == "__main__":
    sys.exit(main())

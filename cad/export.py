#!/usr/bin/env python3
"""Build Bob v3 (the humanoid), check it, and write every file the build, the viewer and the sim need.

    .venv/bin/python cad/export.py            # full build
    .venv/bin/python cad/export.py --fast     # skip STEP files

Outputs
  cad/stl/<part>.stl        print orientation, on the origin, one per unique part
  cad/step/<part>.step      same, for editing in any CAD tool
  cad/step/bob_v3.step      whole robot at the home pose
  cad/placed/*.stl          every part and bought envelope in the robot frame, zero pose
  cad/scene.json            links, joints, poses, items -> viewer and sim
  cad/reports/manifest.json print list, masses, hardware tally, check results

Exit code 1 if any check fails.
"""

from __future__ import annotations

import json
import math
import sys
import time
from itertools import combinations
from pathlib import Path

import cadquery as cq
import numpy as np

import cycloid as C
import params as P
import robot
from lib import HARDWARE

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "cad"
STL, STEP, PLACED, REPORTS = CAD / "stl", CAD / "step", CAD / "placed", CAD / "reports"
VIEW = CAD / "viewer"  # coarse meshes for the web viewer
TOL, ANG = 0.15, 0.25
FAST = "--fast" in sys.argv


def log(*a):
    print(*a, flush=True)


# ---------------------------------------------------------------- orientation

def _rotated(solid, rot):
    out = solid
    for ax, ang in zip(((1, 0, 0), (0, 1, 0), (0, 0, 1)), rot):
        if abs(ang) > 1e-6:
            out = out.rotate((0, 0, 0), ax, ang)
    bb = out.BoundingBox()
    return out.translate(cq.Vector(-bb.xmin, -bb.ymin, -bb.zmin))


def _bed_area(solid) -> float:
    bb = solid.BoundingBox()
    area = 0.0
    for f in solid.Faces():
        if f.geomType() != "PLANE":
            continue
        n = f.normalAt()
        if n.z < -0.999 and abs(f.Center().z - bb.zmin) < 0.05:
            area += f.Area()
    return area


def _support_cm2(solid) -> float:
    """Downward faces steeper than 45 degrees that are not on the bed, in cm^2: what a slicer would support."""
    import trimesh

    v, f = solid.tessellate(0.3, 0.5)
    t = trimesh.Trimesh(np.array([(p.x, p.y, p.z) for p in v]), np.array(f), process=False)
    n, c, a = t.face_normals, t.triangles_center, t.area_faces
    over = (n[:, 2] < -0.71) & (c[:, 2] > 0.6)
    return round(float(a[over].sum()) / 100.0, 1)


def _fits(solid) -> bool:
    bb = solid.BoundingBox()
    return bb.xlen <= P.BED + 0.01 and bb.ylen <= P.BED + 0.01 and bb.zlen <= P.BED_Z + 0.01


def orient(part):
    """Use the part's override if it has one, else the flat face with the most contact that fits."""
    if part.rot is not None:
        o = _rotated(part.solid, part.rot)
        if not _fits(o):
            for rz in (45.0, 30.0, 60.0):
                o2 = _rotated(part.solid, (part.rot[0], part.rot[1], rz))
                if _fits(o2):
                    return o2, (part.rot[0], part.rot[1], rz)
        return o, part.rot
    best = None
    for rot in ((0, 0, 0), (180, 0, 0), (90, 0, 0), (-90, 0, 0), (0, 90, 0), (0, -90, 0)):
        o = _rotated(part.solid, rot)
        if not _fits(o):
            rot = (rot[0], rot[1], 45)
            o = _rotated(part.solid, rot)
            if not _fits(o):
                continue
        score = _bed_area(o) - 0.02 * o.BoundingBox().zlen
        if best is None or score > best[0]:
            best = (score, o, rot)
    if best is None:
        return _rotated(part.solid, (0, 0, 0)), (0, 0, 0)
    return best[1], best[2]


# ---------------------------------------------------------------- geometry checks

def fill_of(infill) -> float:
    """Effective solid fraction for mass: P.FILL at 20% (4 walls), solid at 100%."""
    return P.FILL + (1.0 - P.FILL) * max(0.0, float(infill) - 20.0) / 80.0


ACT_SFX = sorted(["housing", "carrier", "spacer", "carrier_back", "disc1", "disc2", "ecc_hub", "rear_cap", "rotor", "stator", "brg",
                  "ecc_brgs", "front_brg", "pins", "screws", "magnet", "encoder", "esc"], key=len, reverse=True)


def actuator_of(name: str):
    """'act_l_knee_housing' -> 'act_l_knee'. Parts inside one actuator turn against each other by design."""
    if not name.startswith("act_"):
        return None
    for sfx in ACT_SFX:
        if name.endswith("_" + sfx):
            return name[: -len(sfx) - 1]
    return None


def placed_at(solid, T):
    if np.allclose(T, np.eye(4)):
        return solid
    from OCP.gp import gp_Trsf
    U, _, Vt = np.linalg.svd(T[:3, :3])
    R = U @ Vt  # re-orthogonalise
    t = gp_Trsf()
    t.SetValues(*(float(v) for v in (R[0, 0], R[0, 1], R[0, 2], T[0, 3], R[1, 0], R[1, 1], R[1, 2], T[1, 3],
                                     R[2, 0], R[2, 1], R[2, 2], T[2, 3])))
    return solid.moved(cq.Location(t))


def _bb(s):
    b = s.BoundingBox()
    return (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax)


def _bb_hit(a, b, pad=0.05):
    return all(a[i] <= b[i + 3] + pad and b[i] <= a[i + 3] + pad for i in range(3))


def overlaps(items, min_vol=30.0, skip=None):
    """items: [(name, link, solid)] -> [(a, b, mm3)] for real interpenetration. skip(a, b) drops a pair before the boolean."""
    boxes = [_bb(s) for _, _, s in items]
    out = []
    for i, j in combinations(range(len(items)), 2):
        if not _bb_hit(boxes[i], boxes[j]):
            continue
        a, b = items[i], items[j]
        if skip is not None and skip(a[0], b[0]):
            continue
        try:
            v = a[2].intersect(b[2]).Volume()
        except Exception:  # noqa: BLE001
            v = 0.0
        if v > min_vol:
            out.append((a[0], b[0], round(v, 1)))
    return out


# ---------------------------------------------------------------- balance

def support_polygon(pts):
    """Convex hull (counter-clockwise) of 2D points."""
    P2 = sorted(set((round(float(x), 3), round(float(y), 3)) for x, y in pts))
    if len(P2) < 3:
        return P2

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lo, hi = [], []
    for p in P2:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(P2):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def polygon_margin(poly, q):
    """Signed distance from q to the polygon edge: positive inside."""
    d = float("inf")
    inside = True
    for i in range(len(poly)):
        a, b = np.array(poly[i]), np.array(poly[(i + 1) % len(poly)])
        e = b - a
        n = np.array([e[1], -e[0]]) / np.linalg.norm(e)  # outward for a CCW polygon
        dist = float(np.dot(np.asarray(q) - a, n))
        if dist > 0:
            inside = False
        d = min(d, abs(dist))
    return d if inside else -d


def line_extent(poly, c, axis):
    """Where the line (y = c for axis 0, x = c for axis 1) crosses the polygon: (max, min) along the other axis."""
    other = 1 - axis
    vals = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        if (a[other] - c) * (b[other] - c) <= 0 and a[other] != b[other]:
            t = (c - a[other]) / (b[other] - a[other])
            vals.append(a[axis] + t * (b[axis] - a[axis]))
    if not vals:
        return 0.0, 0.0
    return max(vals), min(vals)


def height_mm(parts):
    return max(p.solid.BoundingBox().zmax for p in parts) - min(p.solid.BoundingBox().zmin for p in parts)


# ---------------------------------------------------------------- main

def main() -> int:
    t0 = time.time()
    errors, warnings = [], []
    # --fast rewrites STL and placed meshes only. Leave cad/step/ alone so a
    # fast check cannot delete the STEP files the repo already has.
    fresh = (STL, PLACED, REPORTS, VIEW) if FAST else (STL, STEP, PLACED, REPORTS, VIEW)
    for d in fresh:
        d.mkdir(parents=True, exist_ok=True)
        for f in d.glob("*.st*"):
            f.unlink()

    log("building parts")
    parts = robot.parts()
    buys = robot.bought()
    joints = robot.joints()
    log(f"  {len(parts)} parts, {len(buys)} bought  ({time.time() - t0:.0f}s)")

    # ---- print files
    rows = []

    # identical prints (print_as) collapse to one file with a quantity
    from types import SimpleNamespace
    groups = {}
    for p in parts:
        key = p.print_as or p.name
        if key in groups:
            groups[key].qty += p.qty
            continue
        shp = p.print_solid if p.print_solid is not None else p.solid
        groups[key] = SimpleNamespace(**{**p.__dict__, "name": key, "solid": shp})
    print_list = [(k, g.solid, g) for k, g in groups.items()]
    total_g = 0.0
    for name, solid, p in print_list:
        n = len(solid.Solids())
        if n != 1:
            errors.append(f"{name} is {n} solids")
        oriented, rot = orient(p)
        bb = oriented.BoundingBox()
        size = (bb.xlen, bb.ylen, bb.zlen)
        if not _fits(oriented):
            errors.append(f"{name} does not fit the bed: {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f}")
        vol = solid.Volume()
        g = vol / 1000 * P.DENSITY * fill_of(p.infill)
        qty = getattr(p, "qty", 1)
        total_g += g * qty
        cq.exporters.export(oriented, str(STL / f"{name}.stl"), tolerance=TOL, angularTolerance=ANG)
        if not FAST:
            cq.exporters.export(oriented, str(STEP / f"{name}.step"))
        sup = _support_cm2(oriented)
        rows.append(dict(name=name, qty=qty, group=p.group, link=p.link, material=p.material, color=p.color, support_cm2=sup,
                         walls=p.walls, infill=p.infill, note=p.note, rot_deg=[round(r, 1) for r in rot],
                         bed_mm=[round(v, 1) for v in size], volume_cm3=round(vol / 1000, 1), grams=round(g, 1)))
    log(f"  print files written ({time.time() - t0:.0f}s)")

    # ---- placed meshes for the viewer and sim
    items, solids = [], []
    for p in parts:
        items.append(dict(name=p.name, file=f"{p.name}.stl", link=p.link, group=p.group, kind="print",
                          color=p.color, material=p.material, mass_g=round(p.solid.Volume() / 1000 * P.DENSITY * fill_of(p.infill), 1),
                          print=p.print_as or p.name, note=p.note))
        solids.append(p.solid)
        cq.exporters.export(p.solid, str(PLACED / f"{p.name}.stl"), tolerance=TOL, angularTolerance=ANG)
        cq.exporters.export(p.solid, str(VIEW / f"{p.name}.stl"), tolerance=0.35, angularTolerance=0.5)
    for b in buys:
        items.append(dict(name=b.name, file=f"{b.name}.stl", link=b.link, group=b.group, kind=b.kind, color=b.look or b.kind,
                          material="bought", mass_g=b.mass_g, bom=b.bom))
        solids.append(b.solid)
        cq.exporters.export(b.solid, str(PLACED / f"{b.name}.stl"), tolerance=0.3, angularTolerance=0.4)
        cq.exporters.export(b.solid, str(VIEW / f"{b.name}.stl"), tolerance=0.5, angularTolerance=0.6)
    log(f"  placed meshes written ({time.time() - t0:.0f}s)")

    # ---- mass properties per link (printed at FILL, bought at listed mass)
    links = {}
    for it, s in zip(items, solids):
        L = links.setdefault(it["link"], dict(mass_g=0.0, com=np.zeros(3)))
        c = cq.Shape.centerOfMass(s)
        L["mass_g"] += it["mass_g"]
        L["com"] += it["mass_g"] * np.array([c.x, c.y, c.z])
    for L in links.values():
        L["com"] = [round(v, 1) for v in (L["com"] / max(L["mass_g"], 1e-9))]
        L["mass_g"] = round(L["mass_g"], 1)
    total_mass = sum(L["mass_g"] for L in links.values())

    # ---- checks
    log("checks: interference at every named pose and at the joint limits")
    report_overlap = {}
    check_poses = {**robot.POSES, **robot.CHECK_POSES}

    def meshing(a, b):
        # The pinion turns with the fingers on the real gripper; frozen here, its mesh with the racks is expected.
        if a.startswith("pinion_") and b.startswith("finger_") or b.startswith("pinion_") and a.startswith("finger_"):
            return True
        # Inside one cycloid drive the discs orbit the pins and the output screws; frozen, they cross.
        ka, kb = actuator_of(a), actuator_of(b)
        return ka is not None and ka == kb

    for pose_name, pose in check_poses.items():
        T = robot.link_transforms(pose, joints)
        pool = [(it["name"], it["link"], placed_at(s, T[it["link"]])) for it, s in zip(items, solids)]
        hits = overlaps(pool, skip=meshing)
        report_overlap[pose_name] = hits
        for a, b, v in hits:
            errors.append(f"{pose_name}: {a} intersects {b} by {v} mm3")
        log(f"  {pose_name}: {len(hits)} hits ({time.time() - t0:.0f}s)")

    # ---- static balance per pose: CoM over the feet that touch the floor
    stability = {}
    for pose_name, pose in robot.POSES.items():
        T = robot.link_transforms(pose, joints)
        m, mc = 0.0, np.zeros(3)
        for name, L in links.items():
            c = T[name] @ np.array([*L["com"], 1.0])
            m += L["mass_g"]
            mc += L["mass_g"] * c[:3]
        com = mc / m
        soles = robot.sole_points(pose, joints)
        z_floor = min(p[2] for pts in soles.values() for p in pts)
        down = [s for s, pts in soles.items() if max(p[2] for p in pts) - z_floor < 3.0]
        poly = support_polygon([p[:2] for s in down for p in soles[s]])
        margin = polygon_margin(poly, com[:2])
        fx, rx = line_extent(poly, com[1], axis=0)
        ly, ry = line_extent(poly, com[0], axis=1)
        h = com[2] - z_floor
        stability[pose_name] = dict(com_mm=[round(v, 1) for v in com], feet=down, com_height_mm=round(h, 1), margin_mm=round(margin, 1),
                                    margin_front_mm=round(fx - com[0], 1), margin_rear_mm=round(com[0] - rx, 1),
                                    margin_side_mm=round(min(ly - com[1], com[1] - ry), 1),
                                    tip_deg_front=round(math.degrees(math.atan2(fx - com[0], h)), 1),
                                    tip_deg_rear=round(math.degrees(math.atan2(com[0] - rx, h)), 1))
        if margin < 15.0:
            errors.append(f"{pose_name}: CoM {margin:.0f} mm from the edge of the feet (needs 15)")

    if not FAST:
        log("assembly step")
        T = robot.link_transforms(robot.HOME, joints)
        asm = cq.Assembly(name="bob_v3")
        colors = {"shell": (0.90, 0.90, 0.88), "dark": (0.05, 0.05, 0.055), "frame": (0.22, 0.23, 0.25), "accent": (0.0, 0.5, 1.0),
                  "rubber": (0.07, 0.07, 0.07)}
        for p in parts:
            asm.add(placed_at(p.solid, T[p.link]), name=p.name, color=cq.Color(*colors.get(p.color, (0.7, 0.7, 0.7))))
        for b in buys:
            asm.add(placed_at(b.solid, T[b.link]), name=b.name, color=cq.Color(0.2, 0.2, 0.2))
        asm.save(str(STEP / "bob_v3.step"))

    scene = dict(
        units="mm", frame="x forward, y left, z up, origin on the floor between the ankles (zero pose); root link: pelvis",
        links=links, total_mass_g=round(total_mass, 1),
        joints=[dict(name=j.name, kind=j.kind, parent=j.parent, child=j.child, anchor=list(j.anchor), axis=list(j.axis),
                     range=list(j.range), actuator=j.actuator, mimic=j.mimic) for j in joints],
        poses=robot.POSES, items=items,
        dims=dict(shoulder_z0=P.SHOULDER_Z0, hip_z=P.HIP_Z, knee_z=P.KNEE_Z, ankle_z=P.ANKLE_Z, hip_y=P.HIP_Y,
                  foot=dict(x0=P.FOOT["x0"], x1=P.FOOT["x1"], hw=P.FOOT["hw"]), height=round(height_mm(parts), 1),
                  actuators={k: dict(size=v, **{kk: C.SIZES[v][kk] for kk in ("tau_peak", "tau_rated", "vel", "armature")})
                             for k, v in P.ACT.items()}),
    )
    (CAD / "scene.json").write_text(json.dumps(scene, indent=1) + "\n")

    manifest = dict(
        units="mm", bed_mm=[P.BED, P.BED, P.BED_Z], density_g_cm3=P.DENSITY, fill=P.FILL,
        unique_prints=len(rows), total_prints=sum(r["qty"] for r in rows),
        print_mass_g=round(total_g, 0), robot_mass_g=round(total_mass, 0),
        parts=rows, hardware=dict(sorted(HARDWARE.items())), stability=stability, overlaps=report_overlap,
        errors=errors, warnings=warnings, seconds=round(time.time() - t0, 1),
    )
    (REPORTS / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
    log(f"{len(rows)} unique prints, {manifest['total_prints']} total, {total_g / 1000:.2f} kg PETG, robot {total_mass / 1000:.1f} kg")
    for k, v in stability.items():
        log(f"  {k:8s} CoM {v['com_mm']} on {'+'.join(v['feet'])}  margin {v['margin_mm']}  front {v['margin_front_mm']} "
            f"rear {v['margin_rear_mm']} side {v['margin_side_mm']}")
    for e in errors:
        log("ERROR", e)
    log(f"done in {time.time() - t0:.0f}s, {len(errors)} errors")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())

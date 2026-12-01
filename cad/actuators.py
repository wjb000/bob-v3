"""A1-B actuator family (S / M / L) dropped into Bob v3 in place of the Feetech servos.

Source design: wyat.dev/bob-v3/#actuator (A1-B, in-house BLDC + 50:1 two-disc cycloid, our driver PCB).

Standard interface, every size (local frame: +z is the output, z = 0 is the housing face,
which is where the old servo's horn face sat, so every joint axis and link length is unchanged):
  output boss   Ø BOSS_D, 4 mm proud of the face (it takes the place of the 4 mm servo horn),
                6 x M3 on PCD BOSS_PCD. The child link bolts to the boss end at z = +4.
  housing mount 6 x M3 heat-set inserts on PCD OD - 8 in the rear face (z = 4 - len).
                The parent link holds the housing in a round seat (OD + 1.2) and screws to the rear face.
  cable         one 8 x 14 mm notch in the rear cap on local +x. Two JST-GH 4-pin on the PCB
                (24 V, GND, CAN-H, CAN-L) so each arm is one daisy chain: torso -> J1 -> J2 ... -> J7.
                The parent link has a matching 8 mm channel from the notch.

apply_parts / apply_bought / apply_joints are called from robot.py. They cut the actuator seat
(housing OD + 1.2, pose-invariant because the housing is coaxial with its joint) and the bolt
patterns out of the parent and child links, swap the servo envelopes for actuator envelopes and
swap the joint actuator keys. VARIANT = "servo" gives the old robot back.
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

import params as P
from lib import box, cut, cyl, fuse

VARIANT = "a1b"

# size: OD, length incl. boss, mass g (family.json), boss Ø, boss PCD, cost each at 10 robots (cost.json)
SIZES = {
    "S": dict(od=68.0, length=42.5, mass=332.0, boss=30.0, pcd=22.0, cost=80.0),
    "M": dict(od=80.0, length=50.5, mass=534.0, boss=40.0, pcd=30.0, cost=102.0),
    "L": dict(od=80.0, length=68.5, mass=817.0, boss=40.0, pcd=30.0, cost=133.0),
}
CHILD_FRAC = 0.12  # output flange, pins and boss turn with the child link
SEAT = 1.2  # seat diametral clearance
CARVE_PAD = 0.6


def _frames():
    """Left side and centre: joint -> (face origin, output dir, cable/x dir, size, parent, child). Robot frame, zero pose."""
    import arm as A
    import head as H

    X0, Y0, S = P.SHOULDER_X, P.SHOULDER_Y, P.SHOULDER_Z0
    W = A.W
    J1_FACE = P.J1_FACE_Y - 6.0  # 6 mm inside the old servo face: the link-1 adapter passes the torso wall
    f = {
        "shoulder_pitch": ((X0, J1_FACE, S), (0, 1, 0), (-1, 0, 0), "L", "lift", "link1"),
        "shoulder_roll": ((A.J2_FACE_X, Y0, S), (-1, 0, 0), (0, 0, 1), "L", "link1", "link2"),
        "upper_arm_yaw": ((X0, Y0, A.J3_FACE_Z), (0, 0, -1), (-1, 0, 0), "M", "link2", "link3"),
        "elbow": ((X0, A.J4_FACE_Y, A.E), (0, 1, 0), (0, 0, 1), "M", "link3", "link4"),
        "wrist_pitch": ((X0, A.J5_BODY["y"][1], W), (0, 1, 0), (0, 0, 1), "S", "link4", "link5"),
        "wrist_roll": ((X0, Y0, A.J6_BODY_Z[0]), (0, 0, -1), (-1, 0, 0), "S", "link5", "link6"),
        "gripper": ((X0, Y0, A.J7_BODY_Z[0]), (0, 0, -1), (-1, 0, 0), "S", "link6", "link6"),
    }
    c = {
        "head_pan": ((P.NECK_X, 0.0, S + 47.0), (0, 0, 1), (-1, 0, 0), "S", "lift", "head_pan"),
        "head_tilt": ((H.NX, H.TILT_BODY["y"][1], H.TILT_Z), (0, 1, 0), (-1, 0, 0), "S", "head_pan", "head_tilt"),
    }
    return f, c


def _leg_frames():
    import legs as L
    return L.frames()


def placements():
    """[(name, joint, origin, zdir, xdir, size, parent_link, child_link)] for both arms and the head."""
    f, c = _frames()
    out = []
    for side, sy in (("l", 1), ("r", -1)):
        for j, (o, z, x, s, pa, ch) in f.items():
            m = lambda v: (v[0], sy * v[1], v[2])  # noqa: E731
            pa_ = pa if pa == "lift" else f"{side}_{pa}"
            out.append((f"act_{j}_{side}", f"{side}_{j}", m(o), m(z), m(x), s, pa_, f"{side}_{ch}"))
    for j, (o, z, x, s, pa, ch) in c.items():
        out.append((f"act_{j}", j, o, z, x, s, pa, ch))
    import os
    if os.environ.get("BOB_VARIANT", "wheeled") == "legged":
        for side, sy in (("l", 1), ("r", -1)):
            m = lambda v, sy=sy: (v[0], sy * v[1], v[2])  # noqa: E731
            for j, (o, z, x, s, pa, ch) in _leg_frames().items():
                pa_ = pa if pa == "base" else f"{side}_{pa}"
                out.append((f"act_{j}_{side}", f"{side}_{j}", m(o), m(z), m(x), s, pa_, f"{side}_{ch}"))
    return out


def _local(size):
    """(housing, rear cap, boss, seat, child keep, rear holes, boss holes, cable channel) in the local frame."""
    d = SIZES[size]
    od, L, bd = d["od"], d["length"], d["boss"]
    z0 = 4.0 - L
    housing = cyl((0, 0, z0 + 6.0), "z", od, L - 10.0)
    cap = cut(cyl((0, 0, z0), "z", od - 2.0, 6.0), box(od / 2 - 9.0, od / 2 + 1, -4.0, 4.0, z0 - 1, z0 + 6.5))
    boss = cyl((0, 0, 0.05), "z", bd, 3.95)
    seat = cyl((0, 0, z0 - 0.6), "z", od + SEAT, L - 4.0 + 0.6 + 0.3)  # parent and child: housing seat
    keep = cyl((0, 0, -0.3), "z", bd + 2 * CARVE_PAD, 4.3 + 0.01)  # child: boss pocket
    rear, front = [], []
    for k in range(6):
        a = np.pi / 6 + k * np.pi / 3
        r = (od - 8.0) / 2
        rear.append(cyl((r * np.cos(a), r * np.sin(a), z0 - 10.0), "z", 3.4, 10.2))
        rb = d["pcd"] / 2
        front.append(cyl((rb * np.cos(a), rb * np.sin(a), 4.0), "z", 3.4, 10.0))
    channel = box(od / 2 - 9.0, od / 2 + 8.0, -4.0, 4.0, z0 - 8.0, z0 + 6.0)
    return housing, cap, boss, seat, keep, fuse(*rear), fuse(*front), channel


# Parent part that takes the rear mount plate (fused in), per joint. Clamshells: (a, b) split at x = SHOULDER_X.
PLATE_INTO = {"shoulder_roll": "shoulder", "upper_arm_yaw": "clevis", "elbow": ("upper_arm_a", "upper_arm_b"),
              "wrist_pitch": ("forearm_a", "forearm_b"), "wrist_roll": "wrist", "gripper": "palm", "head_tilt": "neck_yoke"}
PLATE_T = 5.0


SKIRT = {"gripper"}  # plate with a lip down the housing side, to reach the old palm sleeve


def _plate(size, skirt=False):
    d = SIZES[size]
    z0 = 4.0 - d["length"]
    if not skirt:
        return cyl((0, 0, z0 - 0.6 - PLATE_T), "z", d["od"], PLATE_T)
    od = d["od"] + 10.0
    return fuse(cyl((0, 0, z0 - 0.6 - PLATE_T), "z", od, PLATE_T),
                cut(cyl((0, 0, z0 - 0.7), "z", od, 10.0), cyl((0, 0, z0 - 1.0), "z", d["od"] + SEAT, 11.0)))


def _plate_keep(size, skirt=False):
    d = SIZES[size]
    z0 = 4.0 - d["length"]
    od = d["od"] + (10.0 if skirt else 0.0) + 2 * CARVE_PAD
    return cyl((0, 0, z0 - 1.2 - PLATE_T), "z", od, PLATE_T + 1.2 + (10.6 if skirt else 0.0))


def _extras(side, pad=0.0):
    """Extra printed material fused into link 1 (left frame, mirrored for the right): the J1 adapter disc that passes
    the torso wall and bolts to the J1 boss, and two straps from it to the J2 rear plate."""
    import arm as A

    X0, Y0, S = P.SHOULDER_X, P.SHOULDER_Y, P.SHOULDER_Z0
    j1 = P.J1_FACE_Y - 6.0 + 4.0
    j2_rear = A.J2_FACE_X + SIZES["L"]["length"] - 4.0 + 0.6 + PLATE_T
    bits = [cyl((X0, j1 + 0.05 - pad, S), "y", 56.0 + 2 * pad, 126.0 - j1 + 2 * pad)]
    for sz in (1, -1):
        z0, z1 = sorted((S + sz * 20.0, S + sz * 32.0))
        bits.append(box(X0 + 10.0 - pad, j2_rear + pad, P.TORSO_HW + 0.8 - pad, 150.0 + pad, z0 - pad, z1 + pad))  # seat trims it to a saddle
    sol = fuse(*bits)
    return sol if side == "l" else sol.mirror("XZ", (0, 0, 0))


def _place(shape, origin, zdir, xdir):
    import vendor as V

    return V.place([("", shape, "")], origin, xdir=xdir, zdir=zdir)[0][1]


_CACHE = {}


def placed():
    if "p" not in _CACHE:
        rows = []
        for name, j, o, z, x, s, pa, ch in placements():
            loc = [_place(sh, o, z, x) for sh in _local(s)] + [_place(_plate(s, j.endswith(tuple(SKIRT))), o, z, x),
                                                     _place(_plate_keep(s, j.endswith(tuple(SKIRT))), o, z, x)]
            rows.append((name, j, s, pa, ch, loc))
        _CACHE["p"] = rows
    return _CACHE["p"]


def _bb_hit(a, b):
    A, B = a.BoundingBox(), b.BoundingBox()
    return not (A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin)


def _carve(solid, tools):
    hit = [t for t in tools if _bb_hit(solid, t)]
    if not hit:
        return solid
    try:
        out = solid.cut(*hit)
        if out.isNull() or not out.isValid():
            raise ValueError("bad cut")
    except Exception:  # noqa: BLE001  coincident faces: nudge each tool 0.013 mm and cut one at a time
        out = solid
        for t in hit:
            for d in ((0, 0, 0), (0.013, 0.007, 0.011), (-0.011, 0.013, -0.007)):
                try:
                    o = out.cut(t.translate(cq.Vector(*d)))
                    if not o.isNull() and o.isValid() and o.Volume() > 1.0:
                        out = o
                        break
                except Exception:  # noqa: BLE001
                    pass
    out = _main(out)
    return out if out.Volume() > 1.0 else solid


def _main(out):
    """Drop the scraps a seat cuts off an old servo cup (pieces under 20 % of the part's main body)."""
    sols = out.Solids()
    if len(sols) > 1:
        big = max(x.Volume() for x in sols)
        keep = [x for x in sols if x.Volume() > 0.2 * big]
        out = keep[0] if len(keep) == 1 else cq.Compound.makeCompound(keep)
    return out


def apply_parts(parts):
    if VARIANT != "a1b":
        return parts
    tools, plates, others = {}, {}, {}
    for name, j, s, pa, ch, (housing, cap, boss, seat, keep, rear, front, channel, plate, pkeep) in placed():
        tools.setdefault(pa, []).extend([seat, keep, rear, channel])
        tools.setdefault(ch, []).extend([seat, keep, front])
        base = j[2:] if j[1] == "_" else j
        tgt = PLATE_INTO.get(base)
        if tgt:
            side = j[0] if j[1] == "_" else ""
            sfx = f"_{side}" if side else ""
            if ch != pa:
                tools[ch].append(pkeep)
            others.setdefault(pa, []).append((pkeep, tgt if isinstance(tgt, tuple) else (tgt,), sfx))
            if isinstance(tgt, tuple):
                X0 = P.SHOULDER_X
                plates[tgt[0] + sfx] = cut(plate, box(X0, 1e3, -1e3, 1e3, -1e3, 1e3))
                plates[tgt[1] + sfx] = cut(plate, box(-1e3, X0, -1e3, 1e3, -1e3, 1e3))
            else:
                plates[tgt + sfx] = plate
    for side in ("l", "r"):
        plates[f"shoulder_{side}"] = fuse(plates[f"shoulder_{side}"], _extras(side))
    X0, S = P.SHOULDER_X, P.SHOULDER_Z0
    for side, sy in (("l", 1), ("r", -1)):  # link-1 adapter turns in the torso wall and the yoke
        y0, y1 = sorted((sy * (P.J1_FACE_Y - 2.6), sy * 127.0))
        tools["lift"].append(cyl((X0, y0, S), "y", 56.0 + 2 * CARVE_PAD, y1 - y0))
    for p in parts:
        if p.name.startswith("pinion_"):
            continue  # bolts to the J7 boss, below it
        t = list(tools.get(p.link, []))
        for pk, tg, sfx in others.get(p.link, []):
            if p.name not in {x + sfx for x in tg}:
                t.append(pk)
        if p.name.startswith("shoulder_cover"):
            t.append(_extras(p.name[-1], CARVE_PAD))
        if t:
            p.solid = _carve(p.solid, t)
            if "cover" in p.name and len(p.solid.Solids()) > 1:  # cosmetic: keep the main shell
                p.solid = max(p.solid.Solids(), key=lambda x: x.Volume())
        if p.name in plates:
            pl = _carve(plates[p.name], tools.get(p.link, []))
            try:
                f = p.solid.fuse(pl).clean()
                if f.isValid() and f.Volume() > p.solid.Volume():
                    p.solid = _main(f)
            except Exception:  # noqa: BLE001
                pass
    return parts


SERVO_KEYS = {"sts3095", "sts3250", "sts3215"}
# The A1-B driver takes the 36 V pack directly (60 V FETs), so the two 12 V arm converters go,
# and one USB to CAN-FD bridge replaces the two Feetech bus adapters.
DROP = {"buck_12v_arm_l", "buck_12v_arm_r", "servo_bus_r"}


def apply_bought(items):
    if VARIANT != "a1b":
        return items
    from lib import Bought

    out = []
    for b in items:
        if b.bom in SERVO_KEYS or any(b.name == d or b.name.startswith(d + "_") for d in DROP):
            continue
        if b.name == "servo_bus" or b.name.startswith("servo_bus_"):
            b.name = b.name.replace("servo_bus", "can_bridge", 1)
            b.bom = "canfd" if b.bom else b.bom
        out.append(b)
    for name, j, s, pa, ch, (housing, cap, boss, seat, keep, rear, front, channel, plate, pkeep) in placed():
        m = SIZES[s]["mass"]
        key = f"a1b_{s}"
        g = "head" if j.startswith("head") else "arm"
        out.append(Bought(name, housing, pa, g, "actuator", m * (1 - CHILD_FRAC), key, look="anodised"))
        out.append(Bought(f"{name}_cap", cap, pa, g, "actuator", 0.0, key, look="black"))
        out.append(Bought(f"{name}_boss", boss, ch, g, "actuator", m * CHILD_FRAC, "", look="steel"))
    return out


def apply_joints(js):
    if VARIANT != "a1b":
        return js
    size = {j: s for _, j, _, _, _, s, _, _ in placements()}
    for j in js:
        if j.name in size:
            j.actuator = f"a1b_{size[j.name]}"
        elif j.actuator == "sts3215g":
            j.actuator = "a1b_g"
    return js

"""Bob v3 Legged lower body: a sculpted pelvis and tapered 6-DOF legs.

The A1-B actuators sit in flush joint housings. Limb mid-sections taper down
for stiffness, not constant-diameter tubes. The pelvis is a compact waist
and hip, narrower than the torso; the two packs live in a rear backpack,
not a front box. Same torso mate as the wheeled column cap (shoulder 880 mm).

Proportions: hip pitch at 570 mm (~51% of the 1.12 m height), thigh 248 mm,
shin 230 mm, feet 200 x 84 mm and low-profile.
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

import params as P
from lib import Bought, Joint, Part, box, cut, cyl, cyl_between, fuse, hw, rrect

STANDING_LIFT_M = 0.470
STANDING_LIFT_MM = STANDING_LIFT_M * 1000.0

PELVIS_TOP = P.SHOULDER_Z0 + STANDING_LIFT_MM - P.TORSO_BELOW  # 710
HIP_X = P.SHOULDER_X
HIP_Y = 100.0

ANKLE_Z = 92.0
SHANK = 230.0
THIGH = 248.0
KNEE_Z = ANKLE_Z + SHANK
HIP_PITCH_Z = KNEE_Z + THIGH
HIP_Z = HIP_PITCH_Z
ROLL_Z = HIP_PITCH_Z + 24.0
YAW_Z = HIP_PITCH_Z + 52.0
PELVIS_BOT = HIP_PITCH_Z - 28.0  # higher crotch than the old box, more clearance

FOOT_L = 200.0
FOOT_BACK = 52.0
FOOT_W = 84.0
FOOT_H = 14.0
PAD_H = 6.0

WALL = 2.4
CLEAR = 1.0
D_L = 86.0   # L/M can housing
D_M = 86.0
D_THIGH_MID = 58.0
D_SHANK_MID = 50.0
SEAM = 1.6
RING_T = 1.2
RING_OD = 0.8

LIMITS = {
    "hip_yaw": (-0.70, 0.70),
    "hip_roll": (-0.40, 0.55),
    "hip_pitch": (-0.85, 0.70),
    "knee": (0.0, 2.20),
    "ankle_pitch": (-0.70, 0.70),
    "ankle_roll": (-0.35, 0.35),
}

HOME = {
    "hip_yaw": 0.0,
    "hip_roll": 0.04,
    "hip_pitch": -0.14,
    "knee": 0.28,
    "ankle_pitch": -0.14,
    "ankle_roll": 0.0,
}


def split_keep(full, region, name):
    piece = full.intersect(region)
    solids = [s for s in piece.Solids() if s.Volume() > 1]
    if not solids:
        raise ValueError(f"{name}: empty")
    out = solids[0]
    for s in solids[1:]:
        out = fuse(out, s)
    leftover = [s for s in out.Solids() if s.Volume() > 1]
    if len(leftover) > 1:
        acc = leftover[0]
        for s in leftover[1:]:
            c0, c1 = acc.CenterOfBoundBox(), s.CenterOfBoundBox()
            v = cq.Vector(c1.x - c0.x, c1.y - c0.y, c1.z - c0.z)
            h = v.Length
            if h < 0.8:
                acc = fuse(acc, s)
                continue
            acc = fuse(acc, s, cq.Solid.makeCylinder(5.0, h, cq.Vector(c0.x, c0.y, c0.z), v))
        out = acc
    return out


def ball(x, y, z, d):
    return cq.Workplane("XY").transformed(offset=cq.Vector(x, y, z)).sphere(d / 2).val()


def taper_z(x, y, z0, d0, z1, d1):
    lo_z, lo_d, hi_z, hi_d = (z0, d0, z1, d1) if z0 <= z1 else (z1, d1, z0, d0)
    h = hi_z - lo_z
    if h < 0.8:
        return cyl_between("z", (x, y), lo_z, hi_z, max(lo_d, hi_d))
    return cq.Solid.makeCone(lo_d / 2.0, hi_d / 2.0, h, cq.Vector(x, y, lo_z), cq.Vector(0, 0, 1))


def capsule_z(x, y, z0, z1, d):
    lo, hi = (min(z0, z1), max(z0, z1))
    r = d / 2
    if hi - lo <= d + 0.5:
        return ball(x, y, (lo + hi) / 2, d)
    return fuse(cyl_between("z", (x, y), lo + r, hi - r, d), ball(x, y, lo + r, d), ball(x, y, hi - r, d))


def _fillet(s, r):
    try:
        out = s.edges().fillet(r)
        return out if out.Volume() > 1 else s
    except Exception:  # noqa: BLE001
        return s


def _cap_bolts():
    b = P.CAP_BOLT
    return [(P.COL_X + sx * b, sy * b) for sx in (1, -1) for sy in (1, -1)]


def _mirr(s):
    return s.mirror("XZ", (0, 0, 0))


# ---------------------------------------------------------------- pelvis

def pelvis() -> cq.Solid:
    """Sculpted waist and hips, narrower than the torso. No front battery box.

    A stacked-oval loft from a 176 mm waist down to a 90 mm crotch, plus
    compact knuckles that hold the hip yaw/roll/pitch stack.
    """
    top, bot = PELVIS_TOP, PELVIS_BOT
    cx = HIP_X
    # Waist narrower than the 240 mm torso, moderate depth.
    slices = [
        (top, 118, 176),
        (top - 36, 112, 164),
        (ROLL_Z + 8, 108, 130),
        (HIP_PITCH_Z, 100, 96),
        (bot + 6, 96, 84),
    ]
    body = None
    for z, dx, dy in slices:
        sl = rrect(cx, 0, z - 14, z + 14, dx, dy, min(dx, dy) / 2 - 2)
        body = sl if body is None else fuse(body, sl)
    # Hip knuckles: yaw/roll/pitch cans tucked against the waist
    for sy in (1, -1):
        y = sy * HIP_Y
        kn = fuse(
            ball(cx, y, ROLL_Z, D_L),
            capsule_z(cx, y, HIP_PITCH_Z - 8, YAW_Z + 14, D_M),
        )
        body = fuse(body, kn)
    # Torso mate shelf (column-cap M5 square)
    body = fuse(body, rrect(P.COL_X, 0, top - 7, top, 86, 86, 14))
    # Light cavity (wiring only — packs are in the backpack)
    body = cut(body, rrect(cx, 0, bot + 8, top - 14, 78, 64, 18))
    for sy in (1, -1):
        y = sy * HIP_Y
        body = cut(body, cyl((cx, y, YAW_Z - 36), "z", 82.0, 70.0))
        body = cut(body, cyl_between("x", (y, ROLL_Z), cx - 44, cx + 44, 82.0))
        body = cut(body, cyl_between("y", (cx, HIP_PITCH_Z), y - 44, y + 44, 82.0))
        ya, yb = (y - 8, y + 50) if sy > 0 else (y - 50, y + 8)
        body = cut(body, cyl_between("y", (cx, HIP_PITCH_Z), ya, yb, D_L - 8))
    for x, y in _cap_bolts():
        body = cut(body, cyl((x, y, top - 16), "z", P.M5, 20))
        hw("M5x16 socket head + nut (torso to pelvis)", 1)
    body = cut(body, cyl((P.COL_X, 0, top - 16), "z", 22.0, 20))
    # small front lidar bezel
    body = cut(body, cyl_between("x", (0, top - 42), cx + 48, cx + 72, 44.0))
    # switch / charge / e-stop on the rear of the waist
    body = cut(body, cyl((cx - 62, 36, top - 28), "x", 17, 16))
    body = cut(body, cyl((cx - 62, -36, bot + 28), "x", 11, 16))
    body = cut(body, cyl((cx - 28, 0, top + 2), "z", 23, 16))
    hw("M3 heat-set insert", 12)
    hw("M3x16 socket head (pelvis seam)", 6)
    return body


def backpack() -> cq.Solid:
    """Smooth rear pack shell. Holds both 36 V packs, flush and black."""
    # Sits on the back of the waist and rises up the torso back.
    z0, z1 = PELVIS_BOT + 8, PELVIS_TOP + 150
    cx = HIP_X - 78
    body = rrect(cx, 0, z0, z1, 74, 168, 28)
    body = _fillet(body, 12)
    # hollow for two packs (70 mm thick, 200 mm across, 80 mm tall each)
    body = cut(body, rrect(cx, 0, z0 + 8, z1 - 8, 62, 152, 18))
    # hatch face (rear)
    body = cut(body, box(cx - 40, cx - 28, -60, 60, z0 + 20, z1 - 20))
    hw("M3x10 socket head (backpack hatch)", 4)
    hw("M3 heat-set insert", 4)
    return body


def backpack_hatch() -> cq.Solid:
    cx = HIP_X - 86
    z0, z1 = PELVIS_BOT + 28, PELVIS_TOP + 130
    s = rrect(cx, 0, z0, z1, 6, 120, 10)
    for dz in (-40, 40):
        for dy in (-36, 36):
            s = cut(s, cyl((cx, dy, (z0 + z1) / 2 + dz), "x", P.M3, 10))
    return s


def power_shelf() -> cq.Solid:
    """Small shelf in the backpack for the contactor, fuses and 12 V converter."""
    z = PELVIS_BOT + 12
    s = rrect(HIP_X - 78, 0, z, z + 4, 50, 140, 8)
    for dy in (-45, 0, 45):
        s = cut(s, cyl((HIP_X - 78, dy, z - 1), "z", P.M3, 8))
        hw("M3x8 socket head (power shelf)", 1)
        hw("M3 heat-set insert", 1)
    return s


# ---------------------------------------------------------------- legs

def thigh(side: str) -> cq.Solid:
    """Tapered thigh: L housings at hip and knee, slim mid-section."""
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    mid_z = (HIP_PITCH_Z + KNEE_Z) / 2
    body = fuse(
        taper_z(HIP_X, y, HIP_PITCH_Z - 8, D_L - 4, mid_z, D_THIGH_MID),
        taper_z(HIP_X, y, mid_z, D_THIGH_MID, KNEE_Z + 8, D_L - 4),
        ball(HIP_X, y, mid_z, D_THIGH_MID),
        ball(HIP_X, y, HIP_PITCH_Z, D_L),
        ball(HIP_X, y, KNEE_Z, D_L),
        cyl_between("y", (HIP_X, HIP_PITCH_Z), y - 28, y + 28, D_L),
        cyl_between("y", (HIP_X, KNEE_Z), y - 28, y + 28, D_L),
    )
    body = cut(body, cyl_between("z", (HIP_X, y), KNEE_Z + 16, HIP_PITCH_Z - 16, D_THIGH_MID - 2 * WALL))
    body = cut(body, cyl_between("y", (HIP_X, HIP_PITCH_Z), y - 46, y + 46, 82.0))
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 46, y + 46, 82.0))
    body = cut(body, cyl_between("y", (HIP_X, HIP_PITCH_Z), y - 8, y - 52 * sy if sy > 0 else y + 52, D_L - 8))
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 8, y + 52 * sy if sy > 0 else y - 52, D_L - 8))
    hw("M3x16 socket head (thigh shell)", 8)
    hw("M3 heat-set insert", 8)
    return _fillet(body, 1.6)


def shank(side: str) -> cq.Solid:
    """Tapered shin: L housing at the knee, slimmer toward the ankle."""
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    mid_z = (KNEE_Z + ANKLE_Z) / 2
    body = fuse(
        taper_z(HIP_X, y, KNEE_Z - 8, D_L - 4, mid_z, D_SHANK_MID),
        taper_z(HIP_X, y, mid_z, D_SHANK_MID, ANKLE_Z + 8, D_L - 6),
        ball(HIP_X, y, mid_z, D_SHANK_MID),
        ball(HIP_X, y, ANKLE_Z, D_L),
        cyl_between("y", (HIP_X, ANKLE_Z), y - 24, y + 24, D_L),
    )
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 80, y + 80, D_L + 2 * SEAM))
    body = cut(body, ball(HIP_X, y, KNEE_Z, D_L + 2 * SEAM))
    body = cut(body, cyl_between("z", (HIP_X, y), ANKLE_Z + 14, KNEE_Z - 20, D_SHANK_MID - 2 * WALL))
    body = cut(body, cyl_between("y", (HIP_X, ANKLE_Z), y - 42, y + 42, 82.0))
    hw("M3x16 socket head (shank shell)", 6)
    hw("M3 heat-set insert", 6)
    return _fillet(body, 1.6)


def foot(side: str) -> cq.Solid:
    """Low-profile shaped foot: narrower heel, rounded toe, short ankle fairing."""
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    x0, x1 = HIP_X - FOOT_BACK, HIP_X + (FOOT_L - FOOT_BACK)
    # heel narrower than the ball
    heel = rrect(x0 + 28, y, PAD_H, PAD_H + FOOT_H, 58, FOOT_W - 18, 16)
    ball_ = rrect(x1 - 70, y, PAD_H, PAD_H + FOOT_H, 90, FOOT_W, 22)
    toe = rrect(x1 - 28, y, PAD_H, PAD_H + FOOT_H - 1, 56, FOOT_W - 14, 16)
    sole = fuse(heel, ball_, toe)
    house = cyl_between("z", (HIP_X, y), PAD_H + FOOT_H - 2, ANKLE_Z + 6, 64.0)
    joint = cyl_between("y", (HIP_X, ANKLE_Z), y - 22, y + 22, 80.0)
    body = fuse(sole, house, joint)
    # actuator bores leave a wall; do not use the housing OD or the column disappears
    body = cut(body, cyl_between("y", (HIP_X, ANKLE_Z), y - 40, y + 40, 72.0))
    body = cut(body, cyl_between("x", (y, ANKLE_Z), HIP_X - 40, HIP_X + 40, 72.0))
    heel_p = rrect(x0 + 26, y, 0, PAD_H + 0.5, 50, FOOT_W - 22, 12)
    toe_p = rrect(x1 - 32, y, 0, PAD_H + 0.5, 64, FOOT_W - 18, 14)
    body = cut(body, heel_p, toe_p)
    hw("M3x10 socket head (foot / ankle)", 4)
    hw("M3 heat-set insert", 4)
    return body


def _seam_ring_y(x, y, z, d):
    return cut(cyl_between("y", (x, z), y - RING_T / 2, y + RING_T / 2, d + RING_OD),
               cyl_between("y", (x, z), y - RING_T / 2 - 1, y + RING_T / 2 + 1, d - 1.2))


def _halves_x(solid, name):
    return (split_keep(solid, box(-500, HIP_X, -500, 500, -500, 2000), f"{name}_a"),
            split_keep(solid, box(HIP_X, 500, -500, 500, -500, 2000), f"{name}_b"))


def _halves_y(solid, name):
    return (split_keep(solid, box(-500, 500, -500, 0, -500, 2000), f"{name}_l"),
            split_keep(solid, box(-500, 500, 0, 500, -500, 2000), f"{name}_r"))


def _thigh_segments(solid, side):
    mid = (HIP_PITCH_Z + KNEE_Z) / 2
    upper = split_keep(solid, box(-500, 500, -500, 500, mid, 2000), f"thigh_upper_{side}")
    lower = split_keep(solid, box(-500, 500, -500, 500, -500, mid), f"thigh_lower_{side}")
    return upper, lower


def _shank_segments(solid, side):
    mid = (KNEE_Z + ANKLE_Z) / 2
    upper = split_keep(solid, box(-500, 500, -500, 500, mid, 2000), f"shank_upper_{side}")
    lower = split_keep(solid, box(-500, 500, -500, 500, -500, mid), f"shank_lower_{side}")
    return upper, lower


def parts() -> list[Part]:
    out = []
    pel = pelvis()
    pl, pr = _halves_y(pel, "pelvis")
    n_p = "Sculpted pelvis half. Prints on the mid-plane. Bolts to the other half and to the torso on the column-cap M5 square."
    out.append(Part("pelvis_l", pl, "base", "base", color="shell", note=n_p))
    out.append(Part("pelvis_r", pr, "base", "base", color="shell", note=n_p))
    out.append(Part("backpack", backpack(), "base", "base", color="dark",
                    note="Rear backpack shell. Holds both packs, flush on the back. No front battery panel."))
    out.append(Part("backpack_hatch", backpack_hatch(), "base", "base", color="dark",
                    note="Rear backpack hatch. Four M3x10."))
    out.append(Part("pelvis_shelf", power_shelf(), "base", "base", color="frame",
                    note="Power shelf in the backpack: contactor, fuse block, 12 V converter."))
    n_half = "Clamshell half of the tapered limb. Prints on the split face. The A1-B actuator sits inside; the CAN-FD lead runs in the wall."
    n_seg = "Segment of the limb shell, so each print fits a 200 mm bed. Bolts to the neighbouring segment with four M3."
    for side in ("l", "r"):
        sfx = (lambda s: s) if side == "l" else _mirr
        th = sfx(thigh("l")) if side == "r" else thigh("l")
        sh = sfx(shank("l")) if side == "r" else shank("l")
        ft = sfx(foot("l")) if side == "r" else foot("l")
        tu, tl = _thigh_segments(th, side)
        su, sl_ = _shank_segments(sh, side)
        for name, solid, link, note in (
            (f"thigh_upper_{side}", tu, f"{side}_thigh", n_seg),
            (f"thigh_lower_{side}", tl, f"{side}_thigh", n_seg),
            (f"shank_upper_{side}", su, f"{side}_shank", n_seg),
            (f"shank_lower_{side}", sl_, f"{side}_shank", n_seg),
        ):
            a, b = _halves_x(solid, name)
            out.append(Part(f"{name}_a", a, link, "base", color="shell", note=n_half))
            out.append(Part(f"{name}_b", b, link, "base", color="shell", note=n_half))
        fa, fb = _halves_x(ft, f"foot_{side}")
        out.append(Part(f"foot_{side}_a", fa, f"{side}_foot", "base", color="dark",
                        note="Low-profile foot clamshell with a short ankle fairing."))
        out.append(Part(f"foot_{side}_b", fb, f"{side}_foot", "base", color="dark",
                        note="Low-profile foot clamshell."))
        out.append(Part(f"seam_hip_{side}", sfx(_seam_ring_y(HIP_X, HIP_Y, HIP_PITCH_Z, D_L - 2)) if side == "r"
                        else _seam_ring_y(HIP_X, HIP_Y, HIP_PITCH_Z, D_L - 2),
                        "base", "base", color="green",
                        note="Thin lime joint ring at the hip pitch."))
        out.append(Part(f"seam_knee_{side}", sfx(_seam_ring_y(HIP_X, HIP_Y, KNEE_Z, D_L - 2)) if side == "r"
                        else _seam_ring_y(HIP_X, HIP_Y, KNEE_Z, D_L - 2),
                        f"{side}_thigh", "base", color="green",
                        note="Thin lime joint ring at the knee."))
        out.append(Part(f"seam_ankle_{side}", sfx(_seam_ring_y(HIP_X, HIP_Y, ANKLE_Z, D_L - 2)) if side == "r"
                        else _seam_ring_y(HIP_X, HIP_Y, ANKLE_Z, D_L - 2),
                        f"{side}_shank", "base", color="green",
                        note="Thin lime joint ring at the ankle."))
    return out


def bought() -> list[Bought]:
    import vendor as V

    out = []
    cx, top, bot = HIP_X, PELVIS_TOP, PELVIS_BOT
    # Two packs in the backpack, 70 mm thick in X (depth), 200 mm across Y, 80 mm tall, stacked in Z.
    # vendor.battery() local: 80 in X, 200 in Y, 70 tall. Map local X→Z, local Y→Y, local Z→−X.
    pack_x = cx - 78
    for i, sz in enumerate((bot + 16, bot + 16 + 82)):
        origin = (pack_x, 0, sz)
        pieces = V.place(V.battery(), origin, xdir=(0, 0, 1), zdir=(-1, 0, 0))
        name = "battery_l" if i == 0 else "battery_r"
        # dark so they don't read as a coloured front panel
        out += V.boughts(name, pieces, "base", "base", "battery", P.BATT_MASS, "batt36")
        # override look on the pack body
        for b in out[-len(pieces):]:
            if getattr(b, "look", "") == "battery" or (hasattr(b, "look") and b.look == "battery"):
                b.look = "dark"
    lid = V.place(V.rplidar_c1(), (cx + 58, 0, top - 42), xdir=(0, 1, 0), zdir=(1, 0, 0))
    out += V.boughts("lidar", lid, "base", "base", "electronics", 150, "rplidar")
    imu = V.place(V.small_board(25.6, 22.7), (cx + 8, 0, top - 12), xdir=(1, 0, 0), zdir=(0, 0, 1))
    out += V.boughts("imu", imu, "base", "base", "electronics", 8, "bno085")
    es = V.place(V.estop(), (cx - 28, 0, top), xdir=(1, 0, 0), zdir=(0, 0, 1))
    out += V.boughts("estop", es, "base", "base", "electronics", 40, "estop")
    sw = V.place(V.battery_switch(), (cx - 62, 36, top - 28), xdir=(0, 0, 1), zdir=(-1, 0, 0))
    out += V.boughts("main_switch", sw, "base", "base", "electronics", 290, "switch")
    ch = V.place(V.gx16(), (cx - 62, -36, bot + 28), xdir=(0, 0, 1), zdir=(-1, 0, 0))
    out += V.boughts("charge", ch, "base", "base", "electronics", 20, "gx16")
    shelf_z = bot + 16
    out += V.boughts("contactor", V.place(V.contactor(50, 50, 48), (cx - 78, -40, shelf_z), xdir=(1, 0, 0), zdir=(0, 0, 1)),
                     "base", "base", "electronics", 180, "contactor")
    out += V.boughts("fuses", V.place(V.fuse_block(70, 32, 28), (cx - 78, 16, shelf_z), xdir=(1, 0, 0), zdir=(0, 0, 1)),
                     "base", "base", "electronics", 40, "fuses")
    out += V.boughts("buck_12v", V.place(V.finned_buck(25.4, 25.4, 18), (cx - 78, 50, shelf_z), xdir=(1, 0, 0), zdir=(0, 0, 1)),
                     "base", "base", "electronics", 20, "buck12")
    for side, sy in (("l", 1), ("r", -1)):
        y = sy * HIP_Y
        x0, x1 = HIP_X - FOOT_BACK, HIP_X + (FOOT_L - FOOT_BACK)
        heel = rrect(x0 + 26, y, 0, PAD_H, 50, FOOT_W - 22, 12)
        toe = rrect(x1 - 32, y, 0, PAD_H, 64, FOOT_W - 18, 14)
        out += V.boughts(f"foot_pad_heel_{side}", [("", heel, "rubber")], f"{side}_foot", "base", "wheel", 30, "footpad")
        out += V.boughts(f"foot_pad_toe_{side}", [("", toe, "rubber")], f"{side}_foot", "base", "wheel", 40, "footpad")
    return out


def joints() -> list[Joint]:
    L = LIMITS
    out = []
    for side, sy in (("l", 1), ("r", -1)):
        y = sy * HIP_Y
        raw = [
            ("hip_yaw", "base", "hip_yaw", (HIP_X, y, YAW_Z), (0, 0, 1), "a1b_M"),
            ("hip_roll", "hip_yaw", "hip_roll", (HIP_X, y, ROLL_Z), (1, 0, 0), "a1b_L"),
            ("hip_pitch", "hip_roll", "thigh", (HIP_X, y, HIP_PITCH_Z), (0, 1, 0), "a1b_L"),
            ("knee", "thigh", "shank", (HIP_X, y, KNEE_Z), (0, 1, 0), "a1b_L"),
            ("ankle_pitch", "shank", "ankle", (HIP_X, y, ANKLE_Z), (0, 1, 0), "a1b_L"),
            ("ankle_roll", "ankle", "foot", (HIP_X, y, ANKLE_Z), (1, 0, 0), "a1b_M"),
        ]
        for name, pa, ch, anchor, axis, act in raw:
            pa_ = pa if pa == "base" else f"{side}_{pa}"
            ax = axis
            if sy < 0 and name in ("hip_roll", "ankle_roll"):
                ax = (-axis[0], axis[1], axis[2])
            out.append(Joint(f"{side}_{name}", "hinge", pa_, f"{side}_{ch}", anchor, ax, L[name], act))
    return out


def frames():
    return {
        "hip_yaw": ((HIP_X, HIP_Y, YAW_Z), (0, 0, -1), (1, 0, 0), "M", "base", "hip_yaw"),
        "hip_roll": ((HIP_X, HIP_Y, ROLL_Z), (1, 0, 0), (0, 0, -1), "L", "hip_yaw", "hip_roll"),
        "hip_pitch": ((HIP_X, HIP_Y, HIP_PITCH_Z), (0, 1, 0), (0, 0, -1), "L", "hip_roll", "thigh"),
        "knee": ((HIP_X, HIP_Y, KNEE_Z), (0, -1, 0), (0, 0, 1), "L", "thigh", "shank"),
        "ankle_pitch": ((HIP_X, HIP_Y, ANKLE_Z), (0, -1, 0), (0, 0, 1), "L", "shank", "ankle"),
        "ankle_roll": ((HIP_X, HIP_Y, ANKLE_Z + 4.0), (1, 0, 0), (0, 0, 1), "M", "ankle", "foot"),
    }

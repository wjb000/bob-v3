"""Bob v3 Legged lower body: a finished, functional pelvis and two 6-DOF legs.

Same A1-B family as the arms, but the actuators are inside smooth capsule
limbs (the printed shell is the structure). Replaces the wheeled base and the
telescoping column. The upper body is unchanged and sits on the pelvis at the
same height as the wheeled robot with the column nearly at the top (470 mm of
lift), so the shoulder stays at 880 mm.

Proportions (shoulder 880 mm, head top about 1.12 m): hip pitch at 570 mm
(about 51% of height), knee at 322 mm, ankle at 92 mm, feet 220 x 100 mm.

Power lives in the pelvis, low and centred: two 36 V 10S2P hoverboard packs
in parallel (316 Wh, 2.4 kg). At a rough 250–300 W walking draw that is about
55–75 minutes of walking, or around two hours of mixed stand / walk / chore
duty. Always-on 12 V, e-stop, contactor, main switch, fusing, charge port,
lidar and IMU are all on the pelvis, with a CAN-FD daisy-chain down each leg
inside the shell wall.

Each leg:
  hip yaw     M   axis Z   (in the pelvis side pod)
  hip roll    L   axis X   (in the pelvis, under the yaw)
  hip pitch   L   axis Y   (top of the thigh)
  knee        L   axis Y   (in the knee fairing)
  ankle pitch L   axis Y   (in the ankle housing)
  ankle roll  M   axis X   (in the ankle housing)
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

import params as P
from lib import Bought, Joint, Part, box, cut, cyl, cyl_between, fuse, hw, rrect

STANDING_LIFT_M = 0.470
STANDING_LIFT_MM = STANDING_LIFT_M * 1000.0

# Torso bottom (pelvis top) stays at the wheeled mating face.
PELVIS_TOP = P.SHOULDER_Z0 + STANDING_LIFT_MM - P.TORSO_BELOW  # 710
HIP_X = P.SHOULDER_X  # 9 mm, under the shoulder / torso centre
HIP_Y = 100.0         # 200 mm hip width, about the waist

# Joint heights, human-like (hip ~51% of the 1.12 m standing height).
ANKLE_Z = 92.0
SHANK = 230.0
THIGH = 248.0
KNEE_Z = ANKLE_Z + SHANK          # 322
HIP_PITCH_Z = KNEE_Z + THIGH      # 570
HIP_Z = HIP_PITCH_Z  # hip pitch height; used by the sim
ROLL_Z = HIP_PITCH_Z + 24.0       # 594
YAW_Z = HIP_PITCH_Z + 52.0        # 622
PELVIS_BOT = HIP_PITCH_Z - 36.0   # 534, crotch clearance

FOOT_L = 220.0
FOOT_BACK = 60.0
FOOT_W = 100.0
FOOT_H = 22.0
PAD_H = 8.0

# Shell diameters (mm over the A1-B cans: L/M Ø80).
D_HIP = 96.0
D_THIGH = 92.0
D_SHANK = 84.0
D_ANKLE = 88.0
WALL = 3.0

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
    """Intersect a shell; fuse any islands so a hollow clamshell still counts as one part."""
    piece = full.intersect(region)
    solids = [s for s in piece.Solids() if s.Volume() > 30]
    if not solids:
        raise ValueError(f"{name}: empty")
    out = solids[0]
    for s in solids[1:]:
        out = fuse(out, s)
    return out


def ball(x, y, z, d):
    return cq.Workplane("XY").transformed(offset=cq.Vector(x, y, z)).sphere(d / 2).val()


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
    """Rounded monocoque from the torso bolt face down past the hip stack.

    Battery bay in the centre (two packs, long axis fore-aft). Hip yaw/roll
    pods on each side. Split later into left and right halves for the 200 mm bed.
    """
    top, bot = PELVIS_TOP, PELVIS_BOT
    cx, cz = HIP_X, (top + bot) / 2
    # Main body: 240 mm wide, 200 mm deep, rounded.
    body = rrect(cx, 0, bot, top, 200, 240, 36)
    # Hip pods, left and right
    for sy in (1, -1):
        body = fuse(body, capsule_z(HIP_X, sy * HIP_Y, HIP_PITCH_Z - 20, YAW_Z + 28, D_HIP + 8))
    # Torso shelf on top, same M5 square as the column cap
    shelf = rrect(P.COL_X, 0, top - 8, top, 90, 90, 16)
    body = fuse(body, shelf)
    # Cavity: packs + wiring (leave ~3–4 mm walls)
    cavity = rrect(cx, 0, bot + 6, top - 12, 168, 196, 24)
    body = cut(body, cavity)
    # Hip actuator bores
    for sy in (1, -1):
        y = sy * HIP_Y
        body = cut(body, cyl((HIP_X, y, YAW_Z - 40), "z", 82.0, 80.0))  # yaw M, axis Z
        body = cut(body, cyl_between("x", (y, ROLL_Z), HIP_X - 50, HIP_X + 50, 82.0))  # roll L
        body = cut(body, cyl_between("y", (HIP_X, HIP_PITCH_Z), y - 50, y + 50, 82.0))  # pitch L
        # circular mouths so the thigh can swing (pitch)
        ya, yb = (y - 8, y + 56) if sy > 0 else (y - 56, y + 8)
        body = cut(body, cyl_between("y", (HIP_X, HIP_PITCH_Z), ya, yb, D_HIP - 6))
    # Torso bolt holes (clearance) and a central umbilical
    for x, y in _cap_bolts():
        body = cut(body, cyl((x, y, top - 16), "z", P.M5, 20))
        hw("M5x16 socket head + nut (torso to pelvis)", 1)
    body = cut(body, cyl((P.COL_X, 0, top - 16), "z", 22.0, 20))  # cable / umbilical up into the torso
    # Rear hatch opening
    body = cut(body, box(cx - 110, cx - 70, -50, 50, bot + 16, top - 24))
    # Front lidar window
    body = cut(body, cyl_between("x", (0, top - 70), cx + 70, cx + 110, 56.0))
    # Switch and charge holes, rear
    body = cut(body, cyl((cx - 92, 70, top - 36), "x", 17, 16))  # main switch
    body = cut(body, cyl((cx - 92, -70, bot + 36), "x", 11, 16))  # charge GX16
    body = cut(body, cyl((cx - 40, 0, top + 2), "z", 23, 16))  # e-stop, top rear-centre
    hw("M3 heat-set insert", 16)
    hw("M3x16 socket head (pelvis seam)", 8)
    return body


def pelvis_hatch() -> cq.Solid:
    """Rear service hatch over the packs. Four M3 into the pelvis."""
    cx = HIP_X
    s = rrect(cx - 90, 0, PELVIS_BOT + 18, PELVIS_TOP - 26, 8, 96, 8)
    for dz in (-28, 28):
        for dy in (-28, 28):
            s = cut(s, cyl((cx - 90, dy, (PELVIS_BOT + PELVIS_TOP) / 2 + dz), "x", P.M3, 12))
    hw("M3x10 socket head (battery hatch)", 4)
    return s


def power_shelf() -> cq.Solid:
    """Shelf in the pelvis for the contactor, fuse block and 12 V converter."""
    z = PELVIS_BOT + 10
    s = rrect(HIP_X + 40, 0, z, z + 4, 70, 160, 8)
    for dy in (-50, 0, 50):
        s = cut(s, cyl((HIP_X + 40, dy, z - 1), "z", P.M3, 8))
        hw("M3x8 socket head (power shelf)", 1)
        hw("M3 heat-set insert", 1)
    return s


# ---------------------------------------------------------------- legs

def thigh(side: str) -> cq.Solid:
    """Capsule from the hip pitch to the knee, actuator cavities at both ends."""
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    z0, z1 = KNEE_Z - 8, HIP_PITCH_Z + 8
    body = capsule_z(HIP_X, y, z0, z1, D_THIGH)
    mid = capsule_z(HIP_X, y, KNEE_Z + 40, HIP_PITCH_Z - 40, D_THIGH - 8)
    body = fuse(body, mid)
    # knee fairing (axis Y)
    body = fuse(body, cyl_between("y", (HIP_X, KNEE_Z), y - 50, y + 50, D_THIGH))
    # hip-pitch fairing
    body = fuse(body, cyl_between("y", (HIP_X, HIP_PITCH_Z), y - 50, y + 50, D_HIP))
    # cavities and circular seams
    body = cut(body, cyl_between("z", (HIP_X, y), KNEE_Z + 10, HIP_PITCH_Z - 10, 82.0))
    body = cut(body, cyl_between("y", (HIP_X, HIP_PITCH_Z), y - 52, y + 52, 82.0))
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 52, y + 52, 82.0))
    body = cut(body, cyl_between("y", (HIP_X, HIP_PITCH_Z), y - 8, y - 56 * sy if sy > 0 else y + 56, D_HIP - 6))
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 8, y + 56 * sy if sy > 0 else y - 56, D_THIGH - 6))
    hw("M3x16 socket head (thigh shell)", 6)
    hw("M3 heat-set insert", 6)
    return body


def shank(side: str) -> cq.Solid:
    """Capsule from the knee to the ankle."""
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    z0, z1 = ANKLE_Z - 8, KNEE_Z + 8
    body = capsule_z(HIP_X, y, z0, z1, D_SHANK)
    mid = capsule_z(HIP_X, y, ANKLE_Z + 36, KNEE_Z - 36, D_SHANK - 8)
    body = fuse(body, mid)
    body = fuse(body, cyl_between("y", (HIP_X, KNEE_Z), y - 48, y + 48, D_THIGH - 2))
    body = fuse(body, cyl_between("y", (HIP_X, ANKLE_Z), y - 48, y + 48, D_ANKLE))
    body = cut(body, cyl_between("z", (HIP_X, y), ANKLE_Z + 10, KNEE_Z - 10, 74.0))
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 50, y + 50, 82.0))
    body = cut(body, cyl_between("y", (HIP_X, ANKLE_Z), y - 50, y + 50, 82.0))
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 8, y - 56 * sy if sy > 0 else y + 56, D_THIGH - 6))
    hw("M3x16 socket head (shin shell)", 6)
    hw("M3 heat-set insert", 6)
    return body


def foot(side: str) -> cq.Solid:
    """220 x 100 mm foot: sculpted sole, ankle housing, toe and heel pad pockets."""
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    x0, x1 = HIP_X - FOOT_BACK, HIP_X + (FOOT_L - FOOT_BACK)
    xc = (x0 + x1) / 2
    sole = rrect(xc, y, PAD_H, PAD_H + FOOT_H, FOOT_L, FOOT_W, 22)
    # slight toe taper
    toe = rrect(x1 - 40, y, PAD_H, PAD_H + FOOT_H - 2, 80, FOOT_W - 16, 18)
    sole = fuse(sole, toe)
    # ankle housing
    house = capsule_z(HIP_X, y, PAD_H + FOOT_H - 4, ANKLE_Z + 28, D_ANKLE)
    house = fuse(house, cyl_between("y", (HIP_X, ANKLE_Z), y - 48, y + 48, D_ANKLE))
    body = fuse(sole, house)
    body = cut(body, cyl_between("y", (HIP_X, ANKLE_Z), y - 50, y + 50, 82.0))
    body = cut(body, cyl_between("x", (y, ANKLE_Z), HIP_X - 50, HIP_X + 50, 82.0))
    # pad pockets
    heel = rrect(x0 + 28, y, 0, PAD_H + 0.6, 56, FOOT_W - 16, 14)
    toe_p = rrect(x1 - 36, y, 0, PAD_H + 0.6, 72, FOOT_W - 20, 14)
    body = cut(body, heel, toe_p)
    hw("M3x10 socket head (foot / ankle)", 4)
    hw("M3 heat-set insert", 4)
    return body


def _seam_ring_y(x, y, z, d):
    return cut(cyl_between("y", (x, z), y - 1.6, y + 1.6, d + 2.0),
               cyl_between("y", (x, z), y - 2.2, y + 2.2, d - 1.5))


def _halves_x(solid, name):
    return (split_keep(solid, box(-500, HIP_X, -500, 500, -500, 2000), f"{name}_a"),
            split_keep(solid, box(HIP_X, 500, -500, 500, -500, 2000), f"{name}_b"))


def _halves_y(solid, name):
    return (split_keep(solid, box(-500, 500, -500, 0, -500, 2000), f"{name}_l"),
            split_keep(solid, box(-500, 500, 0, 500, -500, 2000), f"{name}_r"))


def _thigh_segments(solid, side):
    """Split a 248 mm thigh into upper/lower so each half fits a 200 mm bed."""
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
    n_p = "Pelvis half. Prints on the mid-plane. Bolts to the other half and to the torso on the column-cap M5 square. Holds both battery packs, the power shelf, lidar and e-stop."
    out.append(Part("pelvis_l", pl, "base", "base", color="shell", note=n_p))
    out.append(Part("pelvis_r", pr, "base", "base", color="shell", note=n_p))
    out.append(Part("pelvis_hatch", pelvis_hatch(), "base", "base", color="dark",
                    note="Rear battery hatch. Four M3x10."))
    out.append(Part("pelvis_shelf", power_shelf(), "base", "base", color="frame",
                    note="Power shelf: contactor, fuse block, 12 V converter."))
    n_half = "Clamshell half of the integrated limb. Prints on the split face. The A1-B actuator sits inside; the CAN-FD lead runs in the wall."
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
                        note="Foot clamshell with the ankle housing. Prints on the split face."))
        out.append(Part(f"foot_{side}_b", fb, f"{side}_foot", "base", color="dark",
                        note="Foot clamshell with the ankle housing."))
        # lime seam rings
        y = (1 if side == "l" else -1) * HIP_Y
        out.append(Part(f"seam_hip_{side}", sfx(_seam_ring_y(HIP_X, HIP_Y, HIP_PITCH_Z, D_HIP - 2)) if side == "r"
                        else _seam_ring_y(HIP_X, HIP_Y, HIP_PITCH_Z, D_HIP - 2),
                        "base", "base", color="accent",
                        note="Lime joint ring at the hip pitch."))
        out.append(Part(f"seam_knee_{side}", sfx(_seam_ring_y(HIP_X, HIP_Y, KNEE_Z, D_THIGH - 2)) if side == "r"
                        else _seam_ring_y(HIP_X, HIP_Y, KNEE_Z, D_THIGH - 2),
                        f"{side}_thigh", "base", color="accent",
                        note="Lime joint ring at the knee."))
        out.append(Part(f"seam_ankle_{side}", sfx(_seam_ring_y(HIP_X, HIP_Y, ANKLE_Z, D_ANKLE - 2)) if side == "r"
                        else _seam_ring_y(HIP_X, HIP_Y, ANKLE_Z, D_ANKLE - 2),
                        f"{side}_shank", "base", color="accent",
                        note="Lime joint ring at the ankle."))
    return out


def bought() -> list[Bought]:
    import vendor as V

    out = []
    cx, top, bot = HIP_X, PELVIS_TOP, PELVIS_BOT
    # Two 36 V 10S2P packs, long axis along X (fore-aft), side by side in Y, low in the bay.
    # vendor.battery() local: 80 in X, 200 in Y, 70 tall. Rotate so 200 is along X, 80 along Y.
    pack_z = bot + 12
    for i, sy in enumerate((1, -1)):
        origin = (cx, sy * 42.0, pack_z)
        pieces = V.place(V.battery(), origin, xdir=(0, 1, 0), zdir=(0, 0, 1))
        out += V.boughts(f"battery_{'l' if sy > 0 else 'r'}", pieces, "base", "base", "battery", P.BATT_MASS, "batt36")
    # Lidar on the pelvis front, about waist height
    lid = V.place(V.rplidar_c1(), (cx + 88, 0, top - 70), xdir=(0, 1, 0), zdir=(1, 0, 0))
    out += V.boughts("lidar", lid, "base", "base", "electronics", 150, "rplidar")
    # IMU on the pelvis roof, for balance
    imu = V.place(V.small_board(25.6, 22.7), (cx + 20, 0, top - 14), xdir=(1, 0, 0), zdir=(0, 0, 1))
    out += V.boughts("imu", imu, "base", "base", "electronics", 8, "bno085")
    # E-stop on the pelvis top
    es = V.place(V.estop(), (cx - 40, 0, top), xdir=(1, 0, 0), zdir=(0, 0, 1))
    out += V.boughts("estop", es, "base", "base", "electronics", 40, "estop")
    # Main switch, rear-left of the pelvis
    sw = V.place(V.battery_switch(), (cx - 92, 70, top - 36), xdir=(0, 0, 1), zdir=(-1, 0, 0))
    out += V.boughts("main_switch", sw, "base", "base", "electronics", 290, "switch")
    # Charge port, rear-low
    ch = V.place(V.gx16(), (cx - 92, -70, bot + 36), xdir=(0, 0, 1), zdir=(-1, 0, 0))
    out += V.boughts("charge", ch, "base", "base", "electronics", 20, "gx16")
    # Contactor, fuse block, 12 V converter on the shelf
    shelf_z = bot + 14
    out += V.boughts("contactor", V.place(V.contactor(50, 50, 48), (cx + 20, -40, shelf_z), xdir=(1, 0, 0), zdir=(0, 0, 1)),
                     "base", "base", "electronics", 180, "contactor")
    out += V.boughts("fuses", V.place(V.fuse_block(70, 32, 28), (cx + 20, 20, shelf_z), xdir=(1, 0, 0), zdir=(0, 0, 1)),
                     "base", "base", "electronics", 40, "fuses")
    out += V.boughts("buck_12v", V.place(V.finned_buck(25.4, 25.4, 18), (cx + 20, 55, shelf_z), xdir=(1, 0, 0), zdir=(0, 0, 1)),
                     "base", "base", "electronics", 20, "buck12")
    # Foot pads
    for side, sy in (("l", 1), ("r", -1)):
        y = sy * HIP_Y
        x0, x1 = HIP_X - FOOT_BACK, HIP_X + (FOOT_L - FOOT_BACK)
        heel = rrect(x0 + 28, y, 0, PAD_H, 56, FOOT_W - 16, 14)
        toe = rrect(x1 - 36, y, 0, PAD_H, 72, FOOT_W - 20, 14)
        out += V.boughts(f"foot_pad_heel_{side}", [("", heel, "rubber")], f"{side}_foot", "base", "wheel", 40, "footpad")
        out += V.boughts(f"foot_pad_toe_{side}", [("", toe, "rubber")], f"{side}_foot", "base", "wheel", 50, "footpad")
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
    """Actuator placements, left side: (origin, zdir, xdir, size, parent, child)."""
    return {
        "hip_yaw": ((HIP_X, HIP_Y, YAW_Z), (0, 0, -1), (1, 0, 0), "M", "base", "hip_yaw"),
        "hip_roll": ((HIP_X, HIP_Y, ROLL_Z), (1, 0, 0), (0, 0, -1), "L", "hip_yaw", "hip_roll"),
        "hip_pitch": ((HIP_X, HIP_Y, HIP_PITCH_Z), (0, 1, 0), (0, 0, -1), "L", "hip_roll", "thigh"),
        "knee": ((HIP_X, HIP_Y, KNEE_Z), (0, -1, 0), (0, 0, 1), "L", "thigh", "shank"),
        "ankle_pitch": ((HIP_X, HIP_Y, ANKLE_Z), (0, -1, 0), (0, 0, 1), "L", "shank", "ankle"),
        "ankle_roll": ((HIP_X, HIP_Y, ANKLE_Z + 4.0), (1, 0, 0), (0, 0, 1), "M", "ankle", "foot"),
    }

"""Six-axis leg: Berkeley Humanoid Lite actuators, Unitree G1 / H1 hip order. Built as the left leg; the right mirrors.

    hip_pitch    c80  axis Y  pelvis -> roll bracket   drum in the side of the pelvis, output outboard
    hip_roll     c80  axis X  roll bracket -> yaw bracket   horizontal drum under the hip, output forward
    hip_yaw      c50  axis Z  yaw bracket -> thigh     vertical drum inside the upper thigh, output down
    knee         c80  axis Y  thigh -> shank           rear outboard, output inboard
    ankle_pitch  c65  axis Y  shank -> ankle           rear inboard, output outboard
    ankle_roll   c50  axis X  ankle -> foot            drum on the instep, output back to the foot plate

Every joint is driven directly by a printed cycloid (cad/cycloid.py), as on BHL. The parent of every joint
holds the actuator by its rear cap, the child bolts to the output flange. Putting hip pitch first and yaw
last (the order of the G1, H1 and Booster T1) keeps the pelvis compact: no drum sits behind the hips, and the
roll and yaw drums live inside a full white upper-thigh shell. The shank is a 20 x 20 aluminium tube in two
printed clamps under a calf shell; the feet get white shoe uppers.
"""

from __future__ import annotations

import math

import cadquery as cq

import cycloid as C
import params as P
from lib import Bought, Joint, Part, arc_shell, box, cut, cyl, cyl_between, fuse, hw, loft, loft_shell, mirror_y, rrect, split_one

Y = P.HIP_Y
T = P.TUBE
CLAMP_H = 26.0
CLAMP_HX = P.TUBE - 2.0  # clamp block half-depth in x
COVER_WALL = 2.4


def up_frame(zdir):
    """xdir for an actuator frame so its local +y (away from the cable exit) points up, or forward on vertical axes."""
    z = tuple(zdir)
    return {
        (1, 0, 0): (0, 1, 0), (-1, 0, 0): (0, -1, 0),
        (0, 1, 0): (-1, 0, 0), (0, -1, 0): (1, 0, 0),
        (0, 0, 1): (0, -1, 0), (0, 0, -1): (0, 1, 0),
    }[z]


# Actuator frames, left leg: (joint, origin of the output face, output direction)
FRAMES = {
    "hip_pitch": ((0.0, P.HP_FACE_Y, P.HIP_Z), (0, 1, 0)),
    "hip_roll": ((P.HR_FACE_X, Y, P.HR_Z), (1, 0, 0)),
    "hip_yaw": ((0.0, Y, P.HY_FACE_Z), (0, 0, -1)),
    "knee": ((0.0, P.KN_FACE_Y, P.KNEE_Z), (0, -1, 0)),
    "ankle_pitch": ((0.0, P.AP_FACE_Y, P.ANKLE_Z), (0, 1, 0)),
    "ankle_roll": ((P.AR_FACE_X, Y, P.ANKLE_Z), (-1, 0, 0)),
}
CHAIN = [("hip_pitch", "pelvis", "hip_pitch"), ("hip_roll", "hip_pitch", "hip_roll"), ("hip_yaw", "hip_roll", "thigh"),
         ("knee", "thigh", "shank"), ("ankle_pitch", "shank", "ankle"), ("ankle_roll", "ankle", "foot")]


def _rear(j, **kw):
    o, z = FRAMES[j]
    return C.rear_mount(P.ACT[j], o, z, up_frame(z), t=P.PLATE, **kw)


def _out(j, **kw):
    o, z = FRAMES[j]
    return C.out_plate(P.ACT[j], o, z, up_frame(z), t=P.PLATE, **kw)


def _keep(j):
    return _rear(j)[2]


# ---------------------------------------------------------------- tube clamps

def _clamp(cx, cy, z0, z1, y0, y1, screw_z):
    """A block round the square tube, reaching from y0 to y1, with a cross screw that pins the tube."""
    blk = rrect(cx, (y0 + y1) / 2, z0, z1, 2 * CLAMP_HX, abs(y1 - y0), 4.0)
    tools = [box(cx - T / 2 - 0.15, cx + T / 2 + 0.15, cy - T / 2 - 0.15, cy + T / 2 + 0.15, z0 - 1, z1 + 1),
             cyl_between("x", (cy, screw_z), cx - 40, cx + 40, P.M3),
             cyl_between("x", (cy, screw_z), cx - 40, cx - T / 2 - 2.0, P.M3_HEAD)]
    h = cq.Workplane("YZ").workplane(offset=cx + T / 2 + 2.0).center(cy, screw_z).polygon(6, P.NUT_AF * 2 / math.sqrt(3)).extrude(20).val()
    tools.append(h)
    hw("M3x30 socket head + nut (tube cross pin)", 1)
    return blk, tools


def _cover_inserts(cx, cy, z, sign):
    """Insert in a clamp's front (+1) or back (-1) face for the cover screw."""
    x = cx + sign * CLAMP_HX
    hw("M3 heat-set insert", 1)
    return cyl_between("x", (cy, z), x - sign * P.M3_INSERT_DEPTH, x + sign * 0.5, P.M3_INSERT)


# ---------------------------------------------------------------- links

ROLL_BAR_Z = (P.HR_Z + 44.0, P.HR_Z + 58.0)  # over the thigh shell's top rim, clear of every angle it sweeps


def roll_bracket() -> cq.Shape:
    """Hip pitch output (outboard disc) down a strap, then back along a bar over the thigh shell and in to the
    roll drum's rear cap. The bar stays more than 61 mm from both the pitch and the roll axis wherever the
    shorts and the thigh shell can reach it."""
    disc, holes = _out("hip_pitch", d=70.0)
    back, back_holes, _ = _rear("hip_roll")
    y0, y1 = P.ROLL_PLATE_Y
    z0, z1 = ROLL_BAR_Z
    xb = P.HR_REAR_X - P.PLATE - 8.0
    strap = box(-26, 26, y0, y1, z0, P.HIP_Z)
    run = box(xb, 26, y0, y1, z0, z1)
    cross = box(xb, P.HR_REAR_X, Y - 20.0, y1, z0, z1)
    s = fuse(disc, back, strap, run, cross)
    return cut(s, holes, back_holes, _keep("hip_roll"))


def yaw_bracket() -> cq.Shape:
    """Hip roll output (a plate in front of the roll drum) down to a shelf over the yaw drum's rear cap."""
    plate, holes = _out("hip_roll", d=76.0)
    shelf, shelf_holes, _ = _rear("hip_yaw")
    x0 = P.HR_FACE_X + P.FL("hip_roll")
    x1 = x0 + P.PLATE
    z_top = P.HY_REAR_Z + P.PLATE
    web = box(x0, x1, Y - 28, Y + 28, P.HY_REAR_Z, P.HR_Z)
    tie = box(P.RH("hip_yaw") - 8, x1, Y - 28, Y + 28, P.HY_REAR_Z, z_top)
    s = fuse(plate, shelf, web, tie)
    tools = [holes, shelf_holes, _keep("hip_yaw")]
    tools += [cyl_between("x", (y, z), x0 - 1, x1 + 1, 2.6) for y, z in THIGH_COVER_SCREWS]
    return cut(s, *tools)


def thigh_bracket() -> cq.Shape:
    """Hip yaw output (a disc under the yaw drum) out to the outboard plate that holds the knee drum's rear cap."""
    disc, holes = _out("hip_yaw", d=74.0)
    plate, plate_holes, _ = _rear("knee")
    y0, y1 = P.THIGH_PLATE_Y
    z_top = P.HY_FACE_Z - P.FL("hip_yaw")
    bridge = box(-22, 22, Y, y1, z_top - P.PLATE, z_top)
    strap = box(-24, 24, y0, y1, P.KNEE_Z, z_top)
    s = fuse(disc, plate, bridge, strap)
    return cut(s, holes, plate_holes, _keep("knee"), cyl((0, Y, z_top - 10), "z", 14, 20))


# Upper-thigh shell, on the yaw bracket: round the roll drum's lower half and the yaw drum. Its walls stay
# 56 mm or more from the roll axis, so the roll drum and the roll bracket's rear plate turn inside it.
THIGH_TOP = P.HR_Z + 14.0
THIGH_BOT = P.HY_FACE_Z + 3.0
THIGH_COVER_SCREWS = [(Y + dy, P.HR_Z - 30.0) for dy in (-18.0, 18.0)]


def thigh_sections():
    # bottom to top (loft_shell opens the first and last sections). Tight corners near the roll drum: the drum
    # lies along x at full radius for its whole length, so round corners would clip its ends.
    return [(THIGH_BOT, 0.0, Y, 46.0, 45.0, 26.0),
            (P.HY_REAR_Z - 20.0, 1.0, Y, 55.0, 54.0, 24.0),
            (P.HR_Z - 4.0, 2.0, Y, 60.0, 60.0, 18.0),
            (THIGH_TOP, 2.0, Y, 59.0, 58.5, 18.0)]


def thigh_cover(sign: int) -> cq.Shape:
    secs = thigh_sections()
    full = loft_shell(secs, COVER_WALL)
    outer = loft(secs)
    half = split_one(full, box(0 if sign > 0 else -200, 200 if sign > 0 else 0, -500, 500, 0, 2000), "thigh_cover")
    adds, tools = [], []
    # side seams: two bolts across x = 0 near the bottom, in bosses on the inner wall
    from lib import clam_bolt
    for dy in (-44.0, 44.0):
        b, t = clam_bolt("x", (0.0, Y + dy, THIGH_BOT + 22.0), 8.0)
        y0, y1 = (Y + dy - 5, Y + dy + 65) if dy > 0 else (Y + dy - 65, Y + dy + 5)  # boss out to the wall
        bx = box(-8, 8, y0, y1, THIGH_BOT + 17, THIGH_BOT + 27)
        adds.append(fuse(b, bx).intersect(outer).intersect(box(0 if sign > 0 else -9, 9 if sign > 0 else 0, -500, 500, 0, 2000)))
        tools += t
    if sign > 0:  # the front half screws to the yaw bracket's front plate
        x_in = P.HR_FACE_X + P.FL("hip_roll") + P.PLATE
        for y, z in THIGH_COVER_SCREWS:
            adds.append(cyl_between("x", (y, z), x_in, 90.0, 10.0).intersect(outer))
            tools.append(cyl_between("x", (y, z), x_in - 1, 120.0, P.M3))
            tools.append(cyl_between("x", (y, z), x_in + 6.0, 120.0, 6.4))
        hw("M3x12 thread-forming (thigh shell)", len(THIGH_COVER_SCREWS))
    return cut(fuse(half, *adds), *tools)


SHANK_UP = (P.KNEE_Z - P.RH("knee") - P.GAP - CLAMP_H, P.KNEE_Z - P.RH("knee") - P.GAP)
SHANK_LO = (P.ANKLE_Z + 78.0, P.ANKLE_Z + 78.0 + CLAMP_H)  # high enough for the toe-up limit (the roll drum swings up)


def shank_upper() -> cq.Shape:
    disc, holes = _out("knee", d=P.RH("knee") * 2)
    tx, ty = P.SHANK_TUBE["x"], P.SHANK_TUBE["y"]
    y0 = P.SHANK_PLATE_Y[0]
    clamp, tools = _clamp(tx, ty, *SHANK_UP, y0, ty + T / 2 + 4, (SHANK_UP[0] + SHANK_UP[1]) / 2)
    tie = box(-T + 2, T - 2, y0, P.SHANK_PLATE_Y[1], SHANK_UP[0], P.KNEE_Z - 20)
    s = fuse(disc, clamp, tie)
    tools += [holes, _cover_inserts(tx, ty, SHANK_UP[0] + 6, 1), _cover_inserts(tx, ty, SHANK_UP[0] + 6, -1)]
    tools += [cyl_between("y", (x, z), P.SHANK_PLATE_Y[0] - 1, P.SHANK_PLATE_Y[1] + 1, 2.6) for x, z in KNEE_SCREWS]
    return cut(s, *tools)


def shank_lower() -> cq.Shape:
    plate, holes, _ = _rear("ankle_pitch")
    tx, ty = P.SHANK_TUBE["x"], P.SHANK_TUBE["y"]
    y0 = P.SHANK_PLATE_Y[0]
    clamp, tools = _clamp(tx, ty, *SHANK_LO, y0, ty + T / 2 + 4, (SHANK_LO[0] + SHANK_LO[1]) / 2)
    tie = box(-T + 2, T - 2, y0, P.SHANK_PLATE_Y[1], P.ANKLE_Z + 20, SHANK_LO[1])
    s = fuse(plate, clamp, tie)
    tools += [holes, _keep("ankle_pitch"), _cover_inserts(tx, ty, SHANK_LO[1] - 6, 1), _cover_inserts(tx, ty, SHANK_LO[1] - 6, -1)]
    return cut(s, *tools)


def ankle_link() -> cq.Shape:
    """Ankle pitch output (outboard disc) forward along a side bar to the roll drum's rear cap on the instep."""
    disc, holes = _out("ankle_pitch", d=P.RH("ankle_pitch") * 2)
    rear, rear_holes, _ = _rear("ankle_roll")
    y0, y1 = P.ANKLE_PLATE_Y
    x1 = P.AR_REAR_X + P.PLATE
    bar = box(0, x1, y0, y1, P.ANKLE_Z - 22, P.ANKLE_Z + 26)
    back = box(P.AR_REAR_X, x1, Y, y1, P.ANKLE_Z - 22, P.ANKLE_Z + 26)
    s = fuse(disc, rear, bar, back)
    return cut(s, holes, rear_holes, _keep("ankle_roll"))


FOOT_FLANGE = dict(x0=P.RH("ankle_pitch") + 1.5, x1=112.0, hw=40.0, z=(P.FOOT["sole"][1], P.FOOT["sole"][1] + 6.0))


def _foot_bolts():
    f = FOOT_FLANGE
    return [(x, Y + dy) for x in (f["x0"] + 9, f["x1"] - 9) for dy in (-f["hw"] + 9, f["hw"] - 9)]


def foot_frame() -> cq.Shape:
    """Roll output plate and a flange that bolts down onto both sole pieces."""
    disc, holes = _out("ankle_roll", d=60.0)
    x0, x1 = P.FOOT_PLATE_X
    f = FOOT_FLANGE
    web = box(x0, x1, Y - 26, Y + 26, f["z"][0], P.ANKLE_Z)
    flange = rrect((f["x0"] + f["x1"]) / 2, Y, f["z"][0], f["z"][1], f["x1"] - f["x0"], 2 * f["hw"], 8.0)
    back = box(f["x0"], x0, Y - 26, Y + 26, f["z"][0], f["z"][1] + 8)  # fillet between web and flange
    s = fuse(disc, web, flange, back)
    tools = [holes]
    for x, y in _foot_bolts():
        tools.append(cyl((x, y, f["z"][0] - 1), "z", P.M3, 10))
        tools.append(cyl((x, y, f["z"][1] - 2.5), "z", P.M3_HEAD, 30))
    hw("M3x12 socket head (foot flange)", len(_foot_bolts()))
    return cut(s, *tools)


def _sole_outline(z0, z1, inset=0.0):
    """Plan view: rounded heel, wider rounded toe."""
    f = P.FOOT
    x0, x1, hw_ = f["x0"] + inset, f["x1"] - inset, f["hw"] - inset
    heel = cyl((x0 + hw_, Y, z0), "z", 2 * hw_, z1 - z0)
    mid = box(x0 + hw_, x1 - hw_, Y - hw_, Y + hw_, z0, z1)
    toe = cyl((x1 - hw_, Y, z0), "z", 2 * hw_, z1 - z0)
    return fuse(heel, mid, toe)


def sole(part: str) -> cq.Shape:
    z0, z1 = P.FOOT["sole"]
    s = _sole_outline(z0, z1)
    sx = P.FOOT["split_x"]
    region = box(-500, sx, -500, 500, -10, 100) if part == "heel" else box(sx, 500, -500, 500, -10, 100)
    s = split_one(s, region, f"sole_{part}")
    tools = []
    for x, y in _foot_bolts():
        tools.append(cyl((x, y, z0 + 2), "z", P.M3_INSERT, z1 - z0))
    # pocket the sole to save mass, keep a 3 mm rim and the bolt bosses
    pocket = _sole_outline(z0 + 4, z1 + 1, inset=4.0).intersect(region)
    for x, y in _foot_bolts():
        pocket = pocket.cut(cyl((x, y, z0), "z", 12, 30))
    tools.append(pocket)
    hw("M3 heat-set insert", sum(1 for x, _ in _foot_bolts() if (x < sx) == (part == "heel")))
    return cut(s, *tools)


def pad(part: str) -> cq.Shape:
    """TPU tread under each sole piece, with grooves."""
    z0, z1 = P.FOOT["pad"]
    s = _sole_outline(z0, z1 + 0.0, inset=1.0)
    sx = P.FOOT["split_x"]
    region = box(-500, sx - 0.5, -500, 500, -10, 100) if part == "heel" else box(sx + 0.5, 500, -500, 500, -10, 100)
    s = split_one(s, region, f"pad_{part}")
    tools = [box(x - 1.2, x + 1.2, Y - 60, Y + 60, z0 - 1, z0 + 1.5) for x in range(-60, 160, 16)]
    return cut(s, *tools)


# ---------------------------------------------------------------- covers (cosmetic, the "white" parts)

def shank_sections():
    z0, z1 = SHANK_LO[0] + 4.0, SHANK_UP[1] - 3.0
    cy = P.SHANK_TUBE["y"] + 14.0
    return [(z0, -4.0, cy, 32.0, 40.0, 18.0),
            (z0 + 0.60 * (z1 - z0), -9.0, cy, 45.0, 46.0, 26.0),
            (z1, -1.0, cy, 37.0, 44.0, 24.0)]


def _cover_half(secs, sign, clamps, tube):
    """Front (sign +1) or back half of a limb cover, with a screw boss onto each clamp's face."""
    full = loft_shell(secs, COVER_WALL)
    outer = loft(secs)
    half = split_one(full, box(0 if sign > 0 else -200, 200 if sign > 0 else 0, -500, 500, 0, 2000), "cover")
    tx, ty = tube
    x_in = tx + sign * CLAMP_HX
    adds, tools = [], []
    for zc in clamps:
        lo, hi = sorted((x_in, sign * 80.0))
        adds.append(cyl_between("x", (ty, zc), lo, hi, 9.0).intersect(outer))
        tools.append(cyl_between("x", (ty, zc), -100, 100, P.M3))
        lo, hi = sorted((x_in + sign * 7.0, sign * 200.0))
        tools.append(cyl_between("x", (ty, zc), lo, hi, 6.4))
    hw("M3x12 button head (limb cover)", len(clamps))
    return cut(fuse(half, *adds), *tools)


def covers():
    st = (P.SHANK_TUBE["x"], P.SHANK_TUBE["y"])
    sh_boss = (SHANK_UP[0] + 6, SHANK_LO[1] - 6)
    return {
        "shank_cover_f": (_cover_half(shank_sections(), 1, sh_boss, st), "shank"),
        "shank_cover_b": (_cover_half(shank_sections(), -1, sh_boss, st), "shank"),
    }


SHOE = dict(z0=P.FOOT["sole"][1], z1=P.FOOT["sole"][1] + 18.0, wall=3.0)


def shoe(part: str) -> cq.Shape:
    """White shoe upper: a rim round the sole's edge, glued on, the Figure 03 sneaker."""
    sh = SHOE
    outer = _sole_outline(sh["z0"], sh["z1"])
    inner = _sole_outline(sh["z0"] - 1, sh["z1"] + 1, inset=sh["wall"])
    rim = outer.cut(inner)
    top = _sole_outline(sh["z1"] - 4, sh["z1"], inset=0.0).cut(_sole_outline(sh["z1"] - 5, sh["z1"] + 1, inset=sh["wall"] + 7))
    s = fuse(rim, top)
    sx = P.FOOT["split_x"]
    region = box(-500, sx - 0.3, -500, 500, -10, 200) if part == "heel" else box(sx + 0.3, 500, -500, 500, -10, 200)
    # leave the instep open over the foot frame's flange and plate
    f = FOOT_FLANGE
    s = s.cut(box(f["x0"] - 2, f["x1"] + 2, Y - f["hw"] - 2, Y + f["hw"] + 2, sh["z0"] - 1, sh["z1"] + 1))
    # ankle opening: no rim within 50 mm of the pitch axis, so the drum and its discs clear it at every foot angle
    s = s.cut(cyl_between("y", (0.0, P.ANKLE_Z), -300, 300, 100.0))
    return split_one(s, region, f"shoe_{part}")


# ---------------------------------------------------------------- caps (white, the Optimus / R1 joint covers)

# Knee cap: rides on the shank, in front of the knee drum. As the knee folds it swings down and away from the thigh.
KNEE_CAP = dict(r_in=P.RH("knee") + 3.0, r_out=P.RH("knee") + 6.5, a0=-50.0, a1=60.0,
                y0=P.SHANK_PLATE_Y[0] - 5.0, y1=P.KN_REAR_Y - 2.0)
KNEE_SCREWS = [(45 * math.cos(math.radians(a)), P.KNEE_Z + 45 * math.sin(math.radians(a))) for a in (-20.0, 35.0)]


def knee_cap() -> cq.Shape:
    c = KNEE_CAP
    ax = dict(ref=(1, 0, 0), side=(0, 0, 1))
    shell = arc_shell("y", (0, 0, P.KNEE_Z), c["r_in"], c["r_out"], c["a0"], c["a1"], c["y0"], c["y1"], **ax)
    flange = arc_shell("y", (0, 0, P.KNEE_Z), 36.0, c["r_out"], c["a0"], c["a1"], c["y0"], P.SHANK_PLATE_Y[0], **ax)
    s = fuse(shell, flange)
    tools = [cyl_between("y", (x, z), c["y0"] - 1, P.SHANK_PLATE_Y[0] + 1, P.M3) for x, z in KNEE_SCREWS]
    hw("M3x10 thread-forming (knee cap)", len(KNEE_SCREWS))
    return cut(s, *tools)


# ---------------------------------------------------------------- assembly

def _m(side):
    return (lambda s: s) if side == "l" else mirror_y


def parts(side: str) -> list[Part]:
    m = _m(side)
    out = []

    def add(name, solid, link, **kw):
        out.append(Part(f"{name}_{side}", m(solid), f"{side}_{link}", "leg", **kw))

    add("roll_bracket", roll_bracket(), "hip_pitch", color="frame", note="Hip pitch output, down the outside and round the back to the roll drum's cap. 5 walls, 40%.")
    add("yaw_bracket", yaw_bracket(), "hip_roll", color="frame", note="Roll output plate and the shelf over the yaw drum.")
    add("thigh_bracket", thigh_bracket(), "thigh", color="frame", note="Yaw output to the knee drum's rear cap.")
    add("thigh_shell_f", thigh_cover(1), "hip_roll", color="shell", walls=3, infill=15,
        note="Front half of the upper-thigh shell. Two screws into the yaw bracket, two seam bolts to the back half.")
    add("thigh_shell_b", thigh_cover(-1), "hip_roll", color="shell", walls=3, infill=15, note="Back half of the upper-thigh shell.")
    add("shank_upper", shank_upper(), "shank", color="frame", note="Knee output and the top tube clamp.")
    add("shank_lower", shank_lower(), "shank", color="frame", note="Ankle pitch rear cap and the bottom tube clamp.")
    add("ankle_link", ankle_link(), "ankle", color="frame", note="Ankle pitch output forward to the roll drum on the instep.")
    add("foot_frame", foot_frame(), "foot", color="dark", note="Roll output plate; the flange bolts the two sole pieces together.")
    add("sole_heel", sole("heel"), "foot", color="dark", note="5 walls, 30%.")
    add("sole_toe", sole("toe"), "foot", color="dark", note="5 walls, 30%.")
    add("tread_heel", pad("heel"), "foot", color="rubber", material="TPU", note="TPU 95A, glued under the sole.")
    add("tread_toe", pad("toe"), "foot", color="rubber", material="TPU", note="TPU 95A.")
    add("shoe_heel", shoe("heel"), "foot", color="shell", walls=3, infill=20, note="White shoe upper, glued round the heel.")
    add("shoe_toe", shoe("toe"), "foot", color="shell", walls=3, infill=20, note="White shoe upper, glued round the toe.")
    add("knee_cap", knee_cap(), "shank", color="shell", walls=3, infill=15, note="White cover in front of the knee drum. Two screws into the shank's output disc.")
    for name, (solid, link) in covers().items():
        add(name, solid, link, color="shell", walls=3, infill=15, note="Calf shell. Two screws into the tube clamps.")
    out += actuators(side)[0]
    return out


def actuators(side: str):
    parts, buys = [], []
    for j, parent, child in CHAIN:
        o, z = FRAMES[j]
        if side == "r":
            o, z = (o[0], -o[1], o[2]), (z[0], -z[1], z[2])
        x = up_frame(z)  # each side builds its own right-handed frame: cable exits down on both legs
        pa = parent if parent == "pelvis" else f"{side}_{parent}"
        p, b = C.instance(f"act_{side}_{j}", P.ACT[j], o, z, x, pa, f"{side}_{child}", "leg")
        parts += p
        buys += b
    return parts, buys


def bought(side: str) -> list[Bought]:
    m = _m(side)
    out = list(actuators(side)[1])
    for name, link, (z0, z1), (tx, ty) in (("shank_tube", "shank", (SHANK_LO[0], SHANK_UP[1]), (P.SHANK_TUBE["x"], P.SHANK_TUBE["y"])),):
        t = box(tx - T / 2, tx + T / 2, ty - T / 2, ty + T / 2, z0 + 0.5, z1 - 0.5).cut(
            box(tx - T / 2 + 1.5, tx + T / 2 - 1.5, ty - T / 2 + 1.5, ty + T / 2 - 1.5, z0, z1))
        out.append(Bought(f"{name}_{side}", m(t), f"{side}_{link}", "leg", "metal", P.TUBE_KG_M * (z1 - z0 - 1), "tube", look="alu"))
    return out


def _mir_axis(a):
    return (-a[0], a[1], -a[2])


AXES = {"hip_roll": (1, 0, 0), "hip_yaw": (0, 0, 1), "hip_pitch": (0, 1, 0), "knee": (0, 1, 0), "ankle_pitch": (0, 1, 0), "ankle_roll": (1, 0, 0)}
ANCHORS = {
    "hip_pitch": (0.0, Y, P.HIP_Z), "hip_roll": (P.HR_FACE_X, Y, P.HR_Z), "hip_yaw": (0.0, Y, P.HY_FACE_Z),
    "knee": (0.0, Y, P.KNEE_Z), "ankle_pitch": (0.0, Y, P.ANKLE_Z), "ankle_roll": (P.AR_FACE_X, Y, P.ANKLE_Z),
}


def joints(side: str) -> list[Joint]:
    sy = 1 if side == "l" else -1
    out = []
    for j, parent, child in CHAIN:
        a = ANCHORS[j]
        ax = AXES[j] if sy > 0 else _mir_axis(AXES[j])
        pa = parent if parent == "pelvis" else f"{side}_{parent}"
        out.append(Joint(f"{side}_{j}", "hinge", pa, f"{side}_{child}", (a[0], sy * a[1], a[2]), ax, P.LIMITS[j], P.ACT[j]))
    return out


def sole_corners(side: str):
    """Foot outline corners at the zero pose (x, y, z) for the support polygon."""
    sy = 1 if side == "l" else -1
    f = P.FOOT
    return [(x, sy * (Y + dy), 0.0) for x in (f["x0"] + 8, f["x1"] - 8) for dy in (-f["hw"] + 8, f["hw"] - 8)]

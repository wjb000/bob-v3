"""Six-axis leg, after the Berkeley Humanoid Lite. Built as the left leg; the right is a mirror.

    hip_roll     c80  axis X  pelvis -> hip_roll link   drum behind the hip, output forward
    hip_yaw      c65  axis Z  hip_roll -> hip_yaw       drum above the hip, output down
    hip_pitch    c80  axis Y  hip_yaw -> thigh          rear inboard, output outboard
    knee         c80  axis Y  thigh -> shank            rear outboard, output inboard
    ankle_pitch  c65  axis Y  shank -> ankle            rear inboard, output outboard
    ankle_roll   c50  axis X  ankle -> foot             drum on the instep, output back to the foot plate

The parent of every joint holds the actuator by its rear cap, the child bolts to the output flange
(cycloid.rear_mount / cycloid.out_plate). The sides alternate down the leg, so the thigh lives on the
outboard plane and the shank on the inboard plane and they pass each other when the knee folds.
The long spans are a 20 x 20 aluminium square tube in two printed clamps; a smooth two-piece cover
hides each tube. The drums stay exposed, dark, the way BHL, Optimus and the R1 show their joints.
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
    "hip_roll": ((P.HR_FACE_X, Y, P.HR_Z), (1, 0, 0)),
    "hip_yaw": ((0.0, Y, P.HY_FACE_Z), (0, 0, -1)),
    "hip_pitch": ((0.0, P.HP_FACE_Y, P.HIP_Z), (0, 1, 0)),
    "knee": ((0.0, P.KN_FACE_Y, P.KNEE_Z), (0, -1, 0)),
    "ankle_pitch": ((0.0, P.AP_FACE_Y, P.ANKLE_Z), (0, 1, 0)),
    "ankle_roll": ((P.AR_FACE_X, Y, P.ANKLE_Z), (-1, 0, 0)),
}
CHAIN = [("hip_roll", "pelvis", "hip_roll"), ("hip_yaw", "hip_roll", "hip_yaw"), ("hip_pitch", "hip_yaw", "thigh"),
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

def hip_roll_link() -> cq.Shape:
    """Output of the roll drum (a plate at x -52..-47) to the top of the yaw drum."""
    plate, holes = _out("hip_roll")
    top, top_holes, _ = _rear("hip_yaw")
    x0 = P.HR_FACE_X + P.FL("hip_roll")
    x1 = x0 + P.PLATE
    z_top = P.HY_REAR_Z + P.PLATE
    web = box(x0, x1, Y - 30, Y + 30, P.HR_Z, z_top)
    bridge = box(x0, 0.0, Y - 30, Y + 30, P.HY_REAR_Z, z_top)
    gusset = box(x0, -P.RH("hip_yaw") - P.GAP, Y - 6, Y + 6, P.HR_Z + 20, z_top)
    s = fuse(plate, top, web, bridge, gusset)
    pilots = [cyl((x, y, P.HY_REAR_Z - 1), "z", 2.6, P.PLATE + 2) for x, y in HIP_SCREWS]
    return cut(s, holes, top_holes, _keep("hip_yaw"), *pilots)


def hip_yaw_link() -> cq.Shape:
    """Yaw output (a disc under the yaw drum) down the inboard side to the hip pitch drum's rear cap."""
    top, top_holes = _out("hip_yaw", d=P.RH("hip_yaw") * 2)
    side, side_holes, _ = _rear("hip_pitch")
    z_top = P.HY_FACE_Z - P.FL("hip_yaw")
    y0, y1 = P.HP_REAR_Y - P.PLATE, P.HP_REAR_Y
    web = box(-22, 22, y0, y1, P.HIP_Z, z_top)
    corner = box(-22, 22, y0, Y - 20, z_top - P.PLATE, z_top)
    s = fuse(top, side, web, corner)
    return cut(s, top_holes, side_holes, _keep("hip_pitch"))


THIGH_UP = (P.HIP_Z - P.RH("hip_pitch") - P.GAP - CLAMP_H, P.HIP_Z - P.RH("hip_pitch") - P.GAP)
THIGH_LO = (P.KNEE_Z + P.RH("knee") + P.GAP, P.KNEE_Z + P.RH("knee") + P.GAP + CLAMP_H)
SHANK_UP = (P.KNEE_Z - P.RH("knee") - P.GAP - CLAMP_H, P.KNEE_Z - P.RH("knee") - P.GAP)
SHANK_LO = (P.ANKLE_Z + 78.0, P.ANKLE_Z + 78.0 + CLAMP_H)  # high enough for the toe-up limit (the roll drum swings up)


def thigh_upper() -> cq.Shape:
    disc, holes = _out("hip_pitch", d=P.RH("hip_pitch") * 2)
    tx, ty = P.THIGH_TUBE["x"], P.THIGH_TUBE["y"]
    y1 = P.THIGH_PLATE_Y[1]
    clamp, tools = _clamp(tx, ty, *THIGH_UP, ty - T / 2 - 4, y1, (THIGH_UP[0] + THIGH_UP[1]) / 2)
    tie = box(-T + 2, T - 2, P.THIGH_PLATE_Y[0], y1, THIGH_UP[0], P.HIP_Z - 20)
    s = fuse(disc, clamp, tie)
    tools += [holes, _cover_inserts(tx, ty, THIGH_UP[0] + 6, 1), _cover_inserts(tx, ty, THIGH_UP[0] + 6, -1)]
    return cut(s, *tools)


def thigh_lower() -> cq.Shape:
    plate, holes, _ = _rear("knee")
    tx, ty = P.THIGH_TUBE["x"], P.THIGH_TUBE["y"]
    y1 = P.THIGH_PLATE_Y[1]
    clamp, tools = _clamp(tx, ty, *THIGH_LO, ty - T / 2 - 4, y1, (THIGH_LO[0] + THIGH_LO[1]) / 2)
    tie = box(-T + 2, T - 2, P.THIGH_PLATE_Y[0], y1, P.KNEE_Z + 20, THIGH_LO[1])
    s = fuse(plate, clamp, tie)
    tools += [holes, _keep("knee"), _cover_inserts(tx, ty, THIGH_LO[1] - 6, 1), _cover_inserts(tx, ty, THIGH_LO[1] - 6, -1)]
    return cut(s, *tools)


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

def thigh_sections():
    z0, z1 = THIGH_LO[0] + 9.0, THIGH_UP[1] - 3.0
    cy = Y + 12.0
    return [(z0, 2.0, cy, 34.0, 42.0, 22.0),
            ((z0 + z1) / 2, -1.0, cy, 45.0, 45.0, 26.0),
            (z1, 0.0, cy, 48.0, 46.0, 28.0)]


def shank_sections():
    z0, z1 = SHANK_LO[0] + 4.0, SHANK_UP[1] - 3.0
    cy = Y - 12.0
    return [(z0, -4.0, cy, 32.0, 40.0, 18.0),
            (z0 + 0.62 * (z1 - z0), -9.0, cy, 43.0, 44.0, 24.0),
            (z1, 0.0, cy, 37.0, 42.0, 24.0)]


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
    tt = (P.THIGH_TUBE["x"], P.THIGH_TUBE["y"])
    st = (P.SHANK_TUBE["x"], P.SHANK_TUBE["y"])
    th_boss = (THIGH_UP[0] + 6, THIGH_LO[1] - 6)
    sh_boss = (SHANK_UP[0] + 6, SHANK_LO[1] - 6)
    return {
        "thigh_cover_f": (_cover_half(thigh_sections(), 1, th_boss, tt), "thigh"),
        "thigh_cover_b": (_cover_half(thigh_sections(), -1, th_boss, tt), "thigh"),
        "shank_cover_f": (_cover_half(shank_sections(), 1, sh_boss, st), "shank"),
        "shank_cover_b": (_cover_half(shank_sections(), -1, sh_boss, st), "shank"),
    }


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


# Hip cap: rides on the roll link, round the yaw drum's front and outboard side, below the roll link's top plate.
HIP_CAP = dict(r_in=P.RH("hip_yaw") + 4.0, r_out=P.RH("hip_yaw") + 7.5, a0=-120.0, a1=130.0,
               z0=P.HY_FACE_Z + 2.0, z1=P.HY_REAR_Z + P.PLATE + 3.0)
HIP_SCREWS = [(36 * math.cos(math.radians(b)), Y + 36 * math.sin(math.radians(b))) for b in (30.0, 90.0)]  # between the cap screws


def hip_cap() -> cq.Shape:
    c = HIP_CAP
    ax = dict(ref=(1, 0, 0), side=(0, 1, 0))
    shell = arc_shell("z", (0, Y, 0), c["r_in"], c["r_out"], c["a0"], c["a1"], c["z0"], P.HY_REAR_Z, **ax)
    ring = arc_shell("z", (0, Y, 0), 30.0, c["r_out"], c["a0"], c["a1"], P.HY_REAR_Z + P.PLATE + 0.01, c["z1"], **ax)
    skirt = arc_shell("z", (0, Y, 0), c["r_in"], c["r_out"], c["a0"], c["a1"], P.HY_REAR_Z - 0.01, c["z1"], **ax)
    s = fuse(shell, ring, skirt)
    tools = [cyl((x, y, P.HY_REAR_Z), "z", P.M3, 20) for x, y in HIP_SCREWS]
    hw("M3x10 thread-forming (hip cap)", len(HIP_SCREWS))
    return cut(s, *tools)


# ---------------------------------------------------------------- assembly

def _m(side):
    return (lambda s: s) if side == "l" else mirror_y


def parts(side: str) -> list[Part]:
    m = _m(side)
    out = []

    def add(name, solid, link, **kw):
        out.append(Part(f"{name}_{side}", m(solid), f"{side}_{link}", "leg", **kw))

    add("hip_roll_link", hip_roll_link(), "hip_roll", color="frame", note="Roll output to the top of the yaw drum. 5 walls, 40%.")
    add("hip_yaw_link", hip_yaw_link(), "hip_yaw", color="frame", note="Yaw output down the inboard side to the hip pitch drum.")
    add("thigh_upper", thigh_upper(), "thigh", color="frame", note="Hip pitch output and the top tube clamp.")
    add("thigh_lower", thigh_lower(), "thigh", color="frame", note="Knee rear cap and the bottom tube clamp.")
    add("shank_upper", shank_upper(), "shank", color="frame", note="Knee output and the top tube clamp.")
    add("shank_lower", shank_lower(), "shank", color="frame", note="Ankle pitch rear cap and the bottom tube clamp.")
    add("ankle_link", ankle_link(), "ankle", color="frame", note="Ankle pitch output forward to the roll drum on the instep.")
    add("foot_frame", foot_frame(), "foot", color="dark", note="Roll output plate; the flange bolts the two sole pieces together.")
    add("sole_heel", sole("heel"), "foot", color="dark", note="5 walls, 30%.")
    add("sole_toe", sole("toe"), "foot", color="dark", note="5 walls, 30%.")
    add("tread_heel", pad("heel"), "foot", color="rubber", material="TPU", note="TPU 95A, glued under the sole.")
    add("tread_toe", pad("toe"), "foot", color="rubber", material="TPU", note="TPU 95A.")
    add("knee_cap", knee_cap(), "shank", color="shell", walls=3, infill=15, note="White cover in front of the knee drum. Two screws into the shank's output disc.")
    add("hip_cap", hip_cap(), "hip_roll", color="shell", walls=3, infill=15, note="White cover round the hip yaw drum. Two screws into the roll link's top plate.")
    for name, (solid, link) in covers().items():
        add(name, solid, link, color="shell", walls=3, infill=15, note="Cover. Two screws into the tube clamps.")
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
    for name, link, (z0, z1), (tx, ty) in (("thigh_tube", "thigh", (THIGH_LO[0], THIGH_UP[1]), (P.THIGH_TUBE["x"], P.THIGH_TUBE["y"])),
                                           ("shank_tube", "shank", (SHANK_LO[0], SHANK_UP[1]), (P.SHANK_TUBE["x"], P.SHANK_TUBE["y"]))):
        t = box(tx - T / 2, tx + T / 2, ty - T / 2, ty + T / 2, z0 + 0.5, z1 - 0.5).cut(
            box(tx - T / 2 + 1.5, tx + T / 2 - 1.5, ty - T / 2 + 1.5, ty + T / 2 - 1.5, z0, z1))
        out.append(Bought(f"{name}_{side}", m(t), f"{side}_{link}", "leg", "metal", P.TUBE_KG_M * (z1 - z0 - 1), "tube", look="alu"))
    return out


def _mir_axis(a):
    return (-a[0], a[1], -a[2])


AXES = {"hip_roll": (1, 0, 0), "hip_yaw": (0, 0, 1), "hip_pitch": (0, 1, 0), "knee": (0, 1, 0), "ankle_pitch": (0, 1, 0), "ankle_roll": (1, 0, 0)}
ANCHORS = {
    "hip_roll": (P.HR_FACE_X, Y, P.HR_Z), "hip_yaw": (0.0, Y, P.HY_FACE_Z), "hip_pitch": (0.0, Y, P.HIP_Z),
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

"""Pelvis, waist and torso.

pelvis   The floating base. A rear plate holds both hip-roll drums by their caps; a spine runs forward
         between them to the deck that carries the waist drum. Printed as two halves bolted on y = 0.
         A dark cover wraps the back and sides of the hip drums.
waist    c65 on the centre line, output up. Exposed, like the Optimus waist.
torso    The waist output plate is the base. Two side frames hold the shoulder-pitch drums by their caps
         and a top plate carries the neck pan servo. The 6S pack stands in the back of the chest, the Pi 5,
         four USB-CAN adapters and the power board in front. A tapered four-piece chest shell, white,
         flares from the waist to the shoulders; the shoulder drums' flanges turn in holes in its sides.
"""

from __future__ import annotations

import math

import cadquery as cq

import cycloid as C
import params as P
from lib import (Bought, Joint, Part, arc_shell, box, clam_bolt, cut, cyl, cyl_between, fuse, hw, loft, loft_shell, rrect,
                 rrect_shell, split_one)
from leg import FRAMES as LEG_FRAMES, up_frame

S = P.SHOULDER_Z0
X0 = P.SHOULDER_X
NX = P.NECK_X
Y = P.HIP_Y


def _mir(f):
    o, z = f
    return (o[0], -o[1], o[2]), (z[0], -z[1], z[2])


def _xd(z):
    return up_frame(tuple(int(round(v)) for v in z))


def _mx(z):
    x = _xd(z)
    return x


def pitch_frames():
    f = LEG_FRAMES["hip_pitch"]
    return {"l": f, "r": _mir(f)}


WAIST = ((0.0, 0.0, P.WAIST_FACE_Z), (0, 0, 1))
J1 = {"l": ((X0, P.J1_FACE_Y, S), (0, 1, 0)), "r": ((X0, -P.J1_FACE_Y, S), (0, -1, 0))}


def _frame_x(side, z):
    """xdir for an actuator frame: cable exit down (or back on vertical axes) on both sides."""
    return _xd(z)


def _rear(k, f, side="l", **kw):
    o, z = f
    return C.rear_mount(k, o, z, _frame_x(side, z), t=P.PLATE, **kw)


def _out(k, f, side="l", **kw):
    o, z = f
    return C.out_plate(k, o, z, _frame_x(side, z), t=P.PLATE, **kw)


# ---------------------------------------------------------------- pelvis
#
# A compact block between the two hip pitch drums' rear caps, and a hollow column up to the waist drum's
# deck (the IMU sits inside it, on the hip centre). Nothing behind the hips: the roll and yaw drums are in
# the thighs. A black "shorts" shell wraps the pitch drums and the column, the Optimus / Figure pelvis.

BLOCK = dict(hx=34.0, z0=P.HIP_Z - 34.0, z1=P.HIP_Z + 62.0)
COLUMN = dict(h=30.0, wall=4.0, flange=6.0)
COLUMN_BOLTS = [(sx * 24.0, sy * 24.0) for sx in (1, -1) for sy in (1, -1)]
IMU_Z = BLOCK["z1"] + COLUMN["flange"]


def pelvis_block() -> cq.Shape:
    k = P.ACT["hip_pitch"]
    adds, tools = [], []
    for side, f in pitch_frames().items():
        plate, holes, keep = _rear(k, f, side)
        adds.append(plate)
        tools += [holes, keep]
    yi = P.HP_REAR_Y - P.PLATE
    blk = box(-BLOCK["hx"], BLOCK["hx"], -yi - 0.01, yi + 0.01, BLOCK["z0"], BLOCK["z1"])
    s = fuse(blk, *adds)
    tools.append(cyl((0, 0, BLOCK["z0"] - 1), "z", 18, BLOCK["z1"] - BLOCK["z0"] + 2))  # cables to the column
    for x, y in COLUMN_BOLTS:
        tools.append(cyl((x, y, BLOCK["z1"] - P.M3_INSERT_DEPTH), "z", P.M3_INSERT, P.M3_INSERT_DEPTH + 0.5))
    # lighten: front and back pockets
    for sx in (1, -1):
        tools.append(box(sx * 14, sx * (BLOCK["hx"] + 1), -yi + 6, yi - 6, BLOCK["z0"] + 8, BLOCK["z1"] - 10))
    hw("M3 heat-set insert", len(COLUMN_BOLTS))
    return cut(s, *tools)


def pelvis_column() -> cq.Shape:
    c = COLUMN
    z0 = BLOCK["z1"]
    tube = rrect_shell(0, 0, z0, P.WAIST_REAR_Z - P.PLATE + 0.01, 2 * c["h"], 2 * c["h"], 10, c["wall"], open_top=True, open_bot=True)
    flange = rrect(0, 0, z0, z0 + c["flange"], 2 * (c["h"] + 4), 2 * (c["h"] + 4), 12)
    deck, deck_holes, waist_keep = _rear(P.ACT["waist_yaw"], WAIST)
    s = fuse(tube, flange, deck)
    tools = [deck_holes, waist_keep, cyl((14, 0, z0 - 1), "z", 14, 10)]  # cable hole beside the IMU
    for x, y in COLUMN_BOLTS:
        tools.append(cyl((x, y, z0 - 1), "z", P.M3, 10))
        tools.append(cyl((x, y, z0 + 3), "z", P.M3_HEAD, 10))
    tools.append(cyl((0, 0, P.WAIST_REAR_Z - P.PLATE - 1), "z", 18, 10))  # cables up to the waist drum
    for sx in (1, -1):
        tools.append(cyl_between("x", (12.0, SHORTS_SCREW_Z), sx * (c["h"] - c["wall"] - 1), sx * (c["h"] + 1), 2.6))
        tools.append(cyl_between("x", (-12.0, SHORTS_SCREW_Z), sx * (c["h"] - c["wall"] - 1), sx * (c["h"] + 1), 2.6))
    hw("M3x10 socket head (pelvis column)", len(COLUMN_BOLTS))
    return cut(s, *tools)


SHORTS = dict(r_in=P.RH("hip_pitch") + 4.5, r_out=P.RH("hip_pitch") + 7.0, a0=45.0, a1=198.0, hx=50.0, hy=48.0,
              z0=P.HIP_Z + P.RH("hip_pitch") + 6.0, z1=P.WAIST_REAR_Z, wall=2.4)  # band: above the drums' mounting plates
SHORTS_SCREW_Z = P.HIP_Z + 120.0


def shorts_half(sign: int) -> cq.Shape:
    """One side of the black pelvis shell: a band round the column and an arc over the hip pitch drum. The arc
    stops where the roll drum swings, so the thigh can go from full flexion to full extension."""
    sh = SHORTS
    y_arc = (P.HP_REAR_Y - 2.0, P.HP_FACE_Y)
    # the band flares from the abdomen's outline at the waist out to the hips, over the pitch drums' tops
    secs = [(sh["z0"], -1.0, 0.0, 58.0, P.HP_FACE_Y - 1.0, 40.0),
            (sh["z0"] + 0.45 * (sh["z1"] - sh["z0"]), -1.0, 0.0, 56.0, 88.0, 40.0),
            (sh["z1"], -2.0, 0.0, 58.0, 64.0, 40.0)]
    band = loft_shell(secs, sh["wall"], open_top=True, open_bot=True)
    band_outer = loft(secs)
    arc = arc_shell("y", (0, 0, P.HIP_Z), sh["r_in"], sh["r_out"], sh["a0"], sh["a1"], y_arc[0] - 0.01, y_arc[1],
                    ref=(1, 0, 0), side=(0, 0, 1))
    end = arc_shell("y", (0, 0, P.HIP_Z), P.RH("hip_pitch") + 1.0, sh["r_out"], sh["a0"], sh["a1"], y_arc[1] - 2.0, y_arc[1],
                    ref=(1, 0, 0), side=(0, 0, 1))  # a lip over the drum's outer rim
    s = fuse(band, arc, end)
    adds, tools = [], []
    for x in (sh["hx"] - 2.0, -(sh["hx"] - 2.0)):
        sx = 1 if x > 0 else -1
        for yb in (12.0, -12.0):
            adds.append(cyl_between("x", (yb, SHORTS_SCREW_Z), sx * COLUMN["h"], sx * 80.0, 9.0).intersect(band_outer))
            tools.append(cyl_between("x", (yb, SHORTS_SCREW_Z), sx * (COLUMN["h"] - 1), sx * 80.0, P.M3))
            tools.append(cyl_between("x", (yb, SHORTS_SCREW_Z), sx * 48.0, sx * 80.0, 6.4))
    s = cut(fuse(s, *adds), *tools)
    half = split_one(s, box(-500, 500, 0, 500, 0, 2000), "shorts")
    hw("M3x12 thread-forming (shorts to column)", 2)
    return half if sign > 0 else half.mirror("XZ", (0, 0, 0))


# ---------------------------------------------------------------- torso frame

BASE = dict(hx0=-72.0, hx1=64.0, hy=87.0, r=34.0)  # base plate outline: just inside the chest shell's hem


def torso_base() -> cq.Shape:
    """Waist output plate, grown into the floor of the chest. The shell lugs screw up into it from below."""
    z0 = P.TORSO_Z0
    disc, holes = _out(P.ACT["waist_yaw"], WAIST)
    b = BASE
    plate = rrect((b["hx0"] + b["hx1"]) / 2, 0, z0, z0 + P.PLATE, b["hx1"] - b["hx0"], 2 * b["hy"], b["r"])
    s = fuse(disc, plate)
    tools = [holes, cyl((0, 0, z0 - 1), "z", 16, 10)]  # cable pass to the pelvis
    tools += [cyl((x, y, z0 - 1), "z", 2.6, P.PLATE + 2) for x, y in ABDOMEN_SCREWS]
    for x, y in _base_lugs():
        tools.append(cyl((x, y, z0 - 1), "z", P.M3, P.PLATE + 2))
        tools.append(cyl((x, y, z0 - 1), "z", P.M3_HEAD, 3.0))
    for x, y in _frame_feet() + _base_bolts():
        tools.append(cyl((x, y, z0 - 1), "z", P.M3, P.PLATE + 2))
        tools.append(cyl((x, y, z0 - 1), "z", P.M3_HEAD, 3.0))
    hw("M3x10 socket head (battery cage, electronics plate)", len(_base_bolts()))
    hw("M3x10 socket head (chest lugs)", len(_base_lugs()))
    hw("M3x12 socket head (torso frame feet)", len(_frame_feet()))
    return cut(s, *tools)


def _base_lugs():
    return [(-40.0, 81.0), (-40.0, -81.0), (30.0, 81.0), (30.0, -81.0), (58.0, 0.0), (-58.0, 62.0), (-58.0, -62.0)]


def _base_bolts():
    """Through the base plate from below: battery cage tabs and the electronics plate foot (inserts in those parts)."""
    bx, by, _ = P.BATT
    w = 2.4
    return [(BATT_C[0], by / 2 + w + 6), (BATT_C[0], -by / 2 - w - 6), (ELEC["x0"] - 7, 26.0), (ELEC["x0"] - 7, -26.0)]


def _frame_feet():
    return [(x, sy * (P.J1_REAR_Y - P.PLATE - 10.0)) for x in (-38.0, 38.0) for sy in (1, -1)]


TOP = dict(z0=S + 30.0, z1=S + 38.0, x0=-60.0, x1=60.0)


def side_frame(side: str) -> cq.Shape:
    """Holds a shoulder pitch drum by its cap. Foot on the base plate, top under the neck plate."""
    sy = 1 if side == "l" else -1
    k = P.ACT["shoulder_pitch"]
    plate, holes, keep = _rear(k, J1[side], side)
    y0, y1 = sorted((sy * (P.J1_REAR_Y - P.PLATE), sy * P.J1_REAR_Y))
    z0 = P.TORSO_Z0 + P.PLATE
    web = box(-48, 48, y0, y1, z0, TOP["z0"])
    yi = sy * (P.J1_REAR_Y - P.PLATE - 14.0)  # clear of the battery cage tabs and the electronics plate
    yf0, yf1 = sorted((yi, sy * P.J1_REAR_Y))
    foot = box(-48, 48, yf0, yf1, z0, z0 + 9.0)
    lip = box(-48, 48, yf0, yf1, TOP["z0"] - 6.0, TOP["z0"])
    s = fuse(plate, web, foot, lip)
    tools = [holes, keep]
    for x, y in _frame_feet():
        if y * sy > 0:
            tools.append(cyl((x, y, z0 - 1), "z", P.M3_INSERT, P.M3_INSERT_DEPTH + 1))
    for x, y in _top_pts():
        if y * sy > 0:
            tools.append(cyl((x, y, TOP["z0"] - P.M3_INSERT_DEPTH), "z", P.M3_INSERT, P.M3_INSERT_DEPTH + 0.5))
    hw("M3 heat-set insert", 4)
    # lightening window under the drum, framed
    tools.append(cq.Workplane("XZ").workplane(offset=-y1).center(0, (z0 + S - P.RH("shoulder_pitch")) / 2 + 2)
                 .sketch().rect(70, S - P.RH("shoulder_pitch") - z0 - 24).vertices().fillet(10).finalize().extrude(y1 - y0).val())
    return cut(s, *tools)


def _top_pts():
    y = P.J1_REAR_Y - P.PLATE - 10.0
    return [(-38.0, y), (38.0, y), (-38.0, -y), (38.0, -y)]


def neck_plate() -> cq.Shape:
    """Bridges the side frames; the pan servo hangs in a cradle under it, horn up."""
    t = TOP
    hy = P.J1_REAR_Y - P.PLATE
    plate = rrect((t["x0"] + t["x1"]) / 2, 0, t["z0"], t["z1"], t["x1"] - t["x0"], 2 * hy - 0.5, 10)
    sx0, sx1 = NX - P.STS_SHAFT_FROM_END - 0.3, NX - P.STS_SHAFT_FROM_END + P.STS_L + 0.3
    cradle = box(sx0 - 3, sx1 + 3, -P.STS_W / 2 - 3.3, P.STS_W / 2 + 3.3, S + 10, t["z0"] + 0.01)
    s = fuse(plate, cradle)
    tools = [box(sx0, sx1, -P.STS_W / 2 - 0.3, P.STS_W / 2 + 0.3, S + 12, t["z1"] + 20),
             box(sx0 + 4, sx1 - 4, -6, 6, S + 5, S + 14)]
    for x, y in _top_pts():
        tools.append(cyl((x, y, t["z0"] - 1), "z", P.M3, 12))
        tools.append(cyl((x, y, t["z1"] - 3), "z", P.M3_HEAD, 12))
    hw("M3x12 socket head (neck plate)", 4)
    return cut(s, *tools)


BATT_C = (-46.0, 0.0)  # as far back as the tapered hem allows
BATT_Z0 = P.TORSO_Z0 + P.PLATE + 2.0


def battery_cage() -> cq.Shape:
    """U-channel round the standing pack, open at the front; a hook-and-loop strap closes it."""
    bx, by, bz = P.BATT
    cx, cy = BATT_C
    z0 = P.TORSO_Z0 + P.PLATE
    w = 2.4
    outer = rrect(cx, cy, z0, BATT_Z0 + bz - 20, bx + 2 * w + 1, by + 2 * w + 1, 5)
    inner = box(cx - bx / 2 - 0.5, cx + bx / 2 + 30, cy - by / 2 - 0.5, cy + by / 2 + 0.5, BATT_Z0, BATT_Z0 + bz)
    floor = box(cx - bx / 2 - w, cx + bx / 2 + w, cy - by / 2 - w, cy + by / 2 + w, z0, BATT_Z0)
    s = cut(fuse(outer, floor), inner)
    tools = [box(cx - 30, cx + 30, cy - 15, cy + 15, z0 - 1, z0 + 1.0)]  # vent under the pack
    for z in (BATT_Z0 + 30, BATT_Z0 + bz - 45):  # strap slots
        tools.append(box(cx + bx / 2 - 6, cx + bx / 2 + 6, -40, 40, z, z + 20))
    for x, y in ((cx - 14, by / 2 + 6), (cx - 14, -by / 2 - 6)):
        pass
    tab_pts = [(cx, by / 2 + w + 6), (cx, -by / 2 - w - 6)]
    adds = [rrect(x, y, z0, z0 + 5, 14, 14, 4) for x, y in tab_pts]
    s = fuse(s, *adds)
    for x, y in tab_pts:
        tools.append(cyl((x, y, z0 - 1), "z", P.M3_INSERT, 6))
    hw("M3 heat-set insert", 2)
    hw("M3x10 socket head (battery cage)", 2)
    return cut(s, *tools)


ELEC = dict(x0=44.0, x1=48.0, hy=56.0, z0=P.TORSO_Z0 + P.PLATE, z1=S - P.RH("shoulder_pitch") - 4.0)


def electronics_plate() -> cq.Shape:
    """Vertical plate at the front of the chest. Pi 5 on the front face, CAN adapters and power on the back."""
    e = ELEC
    plate = cq.Workplane("YZ").workplane(offset=e["x0"]).center(0, (e["z0"] + e["z1"]) / 2).sketch() \
        .rect(2 * e["hy"], e["z1"] - e["z0"]).vertices().fillet(8).finalize().extrude(e["x1"] - e["x0"]).val()
    foot = box(e["x0"] - 14, e["x1"], -34.0, 34.0, e["z0"], e["z0"] + 9)  # between the side frames' feet
    s = fuse(plate, foot)
    yf = P.J1_REAR_Y - P.PLATE - 14.0 - 0.5
    tools = [box(e["x0"] - 1, e["x1"] + 1, yf, 100, e["z0"] - 1, e["z0"] + 10), box(e["x0"] - 1, e["x1"] + 1, -100, -yf, e["z0"] - 1, e["z0"] + 10)]
    for y in (-26.0, 26.0):
        tools.append(cyl((e["x0"] - 7, y, e["z0"] - 1), "z", P.M3_INSERT, P.M3_INSERT_DEPTH + 1))
    hw("M3 heat-set insert", 2)
    for (y, z) in _pi_holes():
        tools.append(cyl_between("x", (y, z), e["x0"] - 1, e["x1"] + 1, 2.6))
    hw("M2.5x10 thread-forming (Pi 5)", 4)
    return cut(s, *tools)


PI_C = (ELEC["x1"], 0.0, ELEC["z0"] + 44.0)


def _pi_holes():
    return [(PI_C[1] + dy, PI_C[2] + dz) for dy in (-29.0, 29.0) for dz in (-24.5, 24.5)]


# ---------------------------------------------------------------- chest shell

def chest_sections():
    c = P.CHEST
    cx = (c["x0"] + c["x1"]) / 2
    hx = (c["x1"] - c["x0"]) / 2
    return [
        (c["z0"], cx - 6, 0.0, hx - 18.0, 91.0, 38.0),
        (c["z0"] + 70.0, cx, 0.0, hx - 2.0, 128.0, 46.0),
        (S, cx, 0.0, hx, c["hw"], 50.0),
        (c["z1"], cx - 4, 0.0, hx - 10.0, c["hw"] - 22.0, 54.0),
    ]


SEAM_X = -50.0  # front / back split, behind the shoulder drums
ESTOP_YZ = (-42.0, 1062.0)


def chest_full() -> cq.Shape:
    c = P.CHEST
    secs = chest_sections()
    shell = loft_shell(secs, c["wall"], open_top=False, open_bot=True)
    outer = loft(secs)
    adds, tools = [], []
    # lugs on the inside of the bottom rim, screwed up from under the base plate. Each lug runs out past the
    # shell and is trimmed by the outer surface, so it always meets the wall.
    zl = P.TORSO_Z0 + P.PLATE
    for x, y in _base_lugs():
        dx, dy = (0.0, math.copysign(1, y)) if abs(y) > 1 else (math.copysign(1, x), 0.0)
        lug = box(min(x - 8, x + dx * 120), max(x + 8, x + dx * 120), min(y - 8, y + dy * 120), max(y + 8, y + dy * 120), zl, zl + 9.0)
        adds.append(lug.intersect(outer))
        tools.append(cyl((x, y, zl - 1), "z", P.M3_INSERT, P.M3_INSERT_DEPTH + 1))
    hw("M3 heat-set insert", len(_base_lugs()))
    # seam bolts: across y = 0 (left / right) and across x = SEAM_X (front / back). out = the way to the wall.
    seams = [("y", (78.0, 0.0, 960.0), (1, 0, 0)), ("y", (86.0, 0.0, 1060.0), (1, 0, 0)), ("y", (60.0, 0.0, c["z1"] - 6.0), (0, 0, 1)),
             ("y", (-80.0, 0.0, 1010.0), (-1, 0, 0)),
             ("x", (SEAM_X, 123.0, 1000.0), (0, 1, 0)), ("x", (SEAM_X, -123.0, 1000.0), (0, -1, 0)),
             ("x", (SEAM_X, 70.0, c["z1"] - 6.0), (0, 0, 1)), ("x", (SEAM_X, -70.0, c["z1"] - 6.0), (0, 0, 1))]
    for axis, p, o in seams:
        b, t = clam_bolt(axis, p, 8.0)
        i = "xyz".index(axis)
        lo = [p[k] - (8.0 if k == i else 5.0) for k in range(3)]
        hi = [p[k] + (8.0 if k == i else 5.0) for k in range(3)]
        for k in range(3):
            if o[k] > 0:
                hi[k] += 60.0
            elif o[k] < 0:
                lo[k] -= 60.0
        adds.append(fuse(b, box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])).intersect(outer))
        tools += t
    s = fuse(shell, *adds)
    # holes: shoulder flanges, neck, e-stop
    r_hole = P.RH("shoulder_pitch") + 1.5  # the drum's front ring shows, like an Optimus shoulder
    tools.append(cyl_between("y", (X0, S), -200, 200, 2 * r_hole))
    tools.append(cyl((NX + 8, 0, c["z1"] - 10), "z", 78, 20))
    tools.append(cyl_between("x", ESTOP_YZ, c["x0"] - 10, c["x0"] + 20, P.ESTOP_HOLE))
    return cut(s, *tools)


def chest_parts():
    full = chest_full()
    out = {}
    for fx, xr in (("front", (SEAM_X, 300)), ("back", (-300, SEAM_X))):
        for sy, yr in (("l", (0, 400)), ("r", (-400, 0))):
            region = box(xr[0], xr[1], yr[0], yr[1], 0, 2000)
            out[f"chest_{fx}_{sy}"] = split_one(full, region, f"chest_{fx}_{sy}")
    return out


# ---------------------------------------------------------------- abdomen

# A dark shell from the chest hem down over the waist drum, the Optimus abdomen. It turns with the torso,
# so it is near-round where it passes over the pelvis. A ring at the top screws up into the base plate,
# outside the screw heads already there (electronics plate r 45, waist flange r 30).
ABDOMEN = dict(z0=P.WAIST_REAR_Z + 12.0, z1=P.TORSO_Z0, ring=(P.RH("waist_yaw") + 4.5, P.RH("waist_yaw") + 11.0), wall=2.4)
ABDOMEN_SCREWS = [(52.0 * math.cos(math.radians(a)), 52.0 * math.sin(math.radians(a))) for a in (60, 180, 300)]


def abdomen() -> cq.Shape:
    a = ABDOMEN
    secs = [(a["z0"], -2.0, 0.0, 58.0, 64.0, 40.0),
            (a["z0"] + 0.55 * (a["z1"] - a["z0"]), -3.0, 0.0, 62.0, 72.0, 40.0),
            (a["z1"], -4.0, 0.0, 68.0, 84.0, 36.0)]
    shell = loft_shell(secs, a["wall"], open_top=True, open_bot=True)
    r0, r1 = a["ring"]
    ring = cyl((0, 0, a["z1"] - 3.0), "z", 2 * 70, 3.0).cut(cyl((0, 0, a["z1"] - 4.0), "z", 2 * r0, 5.0)).intersect(loft(secs))
    s = fuse(shell, ring)
    tools = [cyl((x, y, a["z1"] - 5), "z", P.M3, 10) for x, y in ABDOMEN_SCREWS]
    tools += [cyl((x, y, a["z1"] - 5), "z", P.M3_HEAD, 2.5) for x, y in ABDOMEN_SCREWS]
    hw("M3x8 thread-forming (abdomen)", len(ABDOMEN_SCREWS))
    return cut(s, *tools)


# ---------------------------------------------------------------- assembly

def parts() -> list[Part]:
    out = []
    out.append(Part("pelvis_block", pelvis_block(), "pelvis", "pelvis", color="dark", walls=5, infill=40,
                    note="Holds both hip pitch drums by their rear caps. The column bolts on top."))
    out.append(Part("pelvis_column", pelvis_column(), "pelvis", "pelvis", color="frame", walls=5, infill=40,
                    note="Hollow column up to the waist drum's deck. The IMU sits inside, on the hip centre."))
    out.append(Part("shorts_l", shorts_half(1), "pelvis", "pelvis", color="dark", walls=3, infill=15,
                    note="Black pelvis shell, left half. Two screws into the column."))
    out.append(Part("shorts_r", shorts_half(-1), "pelvis", "pelvis", color="dark", walls=3, infill=15))
    out.append(Part("abdomen", abdomen(), "torso", "torso", color="shell", walls=3, infill=15,
                    note="White abdomen shell over the waist drum, continuing the chest down to the black shorts. Three screws up into the torso base plate."))
    out.append(Part("torso_base", torso_base(), "torso", "torso", color="frame", walls=5, infill=40,
                    note="Waist output plate and the chest floor."))
    out.append(Part("side_frame_l", side_frame("l"), "torso", "torso", color="frame", walls=5, infill=40,
                    note="Left shoulder pitch drum's cap."))
    out.append(Part("side_frame_r", side_frame("r"), "torso", "torso", color="frame", walls=5, infill=40))
    out.append(Part("neck_plate", neck_plate(), "torso", "torso", color="frame", note="Pan servo cradle; ties the frames."))
    out.append(Part("battery_cage", battery_cage(), "torso", "torso", color="frame", walls=3, infill=20,
                    note="The pack stands in it; a strap closes the front."))
    out.append(Part("electronics_plate", electronics_plate(), "torso", "torso", color="frame", walls=3, infill=20,
                    note="Pi 5 in front, CAN adapters and the power board behind."))
    for name, solid in chest_parts().items():
        out.append(Part(name, solid, "torso", "torso", color="shell", walls=3, infill=15,
                        note="Chest shell. Seam bolts inside; lugs screw up from under the base plate."))
    out += actuators()[0]
    return out


def actuators():
    parts, buys = [], []
    o, z = WAIST
    p, b = C.instance("act_waist", P.ACT["waist_yaw"], o, z, _frame_x("l", z), "pelvis", "torso", "pelvis")
    parts += p
    buys += b
    for side in ("l", "r"):
        o, z = J1[side]
        p, b = C.instance(f"act_{side}_shoulder_pitch", P.ACT["shoulder_pitch"], o, z, _frame_x(side, z), "torso",
                          f"{side}_link1", "arm")
        parts += p
        buys += b
    return parts, buys


def bought() -> list[Bought]:
    import vendor as V

    out = list(actuators()[1])
    bx, by, bz = P.BATT
    out += V.boughts("battery", V.place(V.lipo(), (BATT_C[0], BATT_C[1], BATT_Z0)), "torso", "torso", "battery", P.BATT_MASS, "battery")
    out += V.boughts("pi5", V.place(V.pi5(), PI_C, xdir=(0, 1, 0), zdir=(1, 0, 0)), "torso", "torso", "electronics", 75, "pi5")
    e = ELEC
    xb = e["x0"]  # back face of the electronics plate: boards stand off it, facing back
    zc = e["z1"] - 28.0  # a row of four CAN adapters across the top of the plate's back face
    boards = [(f"can_{i}", (xb, y, zc), V.small_board(48, 20, (8, 8, 1.2)), 6, "canable", (0, 0, 1))
              for i, y in enumerate((-42.0, -14.0, 14.0, 42.0))]
    boards.append(("servo_bus", (xb, 0.0, e["z0"] + 18.0), V.small_board(42, 18, (6, 6, 1)), 8, "busadapter", (0, 1, 0)))
    for name, (x, y, z), pcs, mass, key, xd in boards:
        out += V.boughts(name, V.place(pcs, (x - 1.6 - 4.0, y, z), xdir=xd, zdir=(-1, 0, 0)), "torso", "torso", "electronics", mass, key)
    out += V.boughts("power_board", V.place(V.fuse_block(46, 36, 24), (4.0, 0.0, e["z0"] + 0.5)), "torso", "torso", "electronics", 60, "fuse")
    out += V.boughts("buck_12v", V.place(V.small_board(25.4, 25.4, (10, 10, 4)), (0.0, 76.0, e["z0"] + 2.0)), "torso", "torso",
                     "electronics", 8, "pololu12")
    out += V.boughts("buck_5v", V.place(V.small_board(25.4, 25.4, (10, 10, 4)), (0.0, -76.0, e["z0"] + 2.0)), "torso", "torso",
                     "electronics", 8, "pololu5")
    out += V.boughts("estop", V.place(V.estop(), (P.CHEST["x0"] - 0.5, ESTOP_YZ[0], ESTOP_YZ[1]), xdir=(0, 1, 0), zdir=(-1, 0, 0)),
                     "torso", "torso", "electronics", 80, "estop")
    out += V.boughts("pan_servo", V.place(V.sts3215(), (NX, 0, S + 47)), "torso", "torso", "actuator", P.STS_MASS, "sts3215")
    out += V.boughts("imu", V.place(V.small_board(25, 20, (5, 5, 1)), (-6.0, 0.0, IMU_Z)), "pelvis", "pelvis",
                     "electronics", 5, "imu")
    out += V.boughts("speaker", V.place(V.speaker(), (P.CHEST["x1"] - 12.0, 0.0, 1005.0), xdir=(0, 1, 0), zdir=(1, 0, 0)), "torso", "torso",
                     "electronics", 40, "speaker")
    return out


def joints() -> list[Joint]:
    o, _ = WAIST
    return [Joint("waist_yaw", "hinge", "pelvis", "torso", (0.0, 0.0, o[2]), (0, 0, 1), P.LIMITS["waist_yaw"], P.ACT["waist_yaw"])]

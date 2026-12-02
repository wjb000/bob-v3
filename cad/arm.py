"""Seven-axis arm (six joints plus the jaw). Built as the left arm; the right is a mirror.

J1 shoulder pitch  c65 cycloid  axis Y   (rear cap on the torso side frame, output outboard)
J2 shoulder roll   c65 cycloid  axis X   (rear cap on the shoulder bracket, output back)
J3 upper-arm yaw   c50 cycloid  axis Z   (rear cap on the clevis, output down)
J4 elbow           c50 cycloid  axis Y   (rear cap on the upper arm, output outboard)
J5 wrist pitch     STS3250      axis Y   (bottom of the forearm)
J6 wrist roll      STS3215      axis Z   (in the wrist clevis)
J7 jaw             STS3215      axis X   (in the palm)

J1 to J4 are the Berkeley Humanoid Lite style cycloidal drives in cad/cycloid.py. The forearm, wrist and
parallel gripper are Bob's own. The hand is turned 90 degrees about the forearm so the jaws open fore and
aft: with the arm hanging, the palm faces the thigh like a person's.
"""

from __future__ import annotations

import math

import cadquery as cq

import cycloid as C
import params as P
from lib import Bought, Joint, Part, arc_shell, box, cut, cyl, cyl_between, fuse, hexagon, hw, rrect, split_one, tube_between

X0 = P.SHOULDER_X
Y0 = P.SHOULDER_Y
S = P.SHOULDER_Z0
E = S - P.UPPER_ARM
W = E - P.FOREARM
J3_FACE_Z = S + P.J3_FACE
J4_FACE_Y = P.J4_FACE_Y
HAND_TURN = 90.0  # degrees about the forearm axis, applied to the palm, the fingers and what rides on them
# cycloid frames: (origin of the output face, output direction), left arm
CY = {
    "j1": ((X0, P.J1_FACE_Y, S), (0, 1, 0)),
    "j2": ((P.J2_FACE_X, Y0, S), (-1, 0, 0)),
    "j3": ((X0, Y0, J3_FACE_Z), (0, 0, -1)),
    "j4": ((X0, J4_FACE_Y, E), (0, 1, 0)),
}
CY_JOINT = {"j1": "shoulder_pitch", "j2": "shoulder_roll", "j3": "upper_arm_yaw", "j4": "elbow"}


def _xdir(z):
    from leg import up_frame

    return up_frame(tuple(z))


def _rear(j, **kw):
    o, z = CY[j]
    return C.rear_mount(P.ACT[CY_JOINT[j]], o, z, _xdir(z), t=P.PLATE, **kw)


def _out(j, **kw):
    o, z = CY[j]
    return C.out_plate(P.ACT[CY_JOINT[j]], o, z, _xdir(z), t=P.PLATE, **kw)


# wrist-roll servo, shaft down on the arm axis
J6_BODY_Z = (W - 81.0, W - 46.0)
J6_HORN_Z = J6_BODY_Z[0] - 4.0
# jaw servo, shaft along +X


def _horn_holes(center, axis, face, outward, depth=12):
    tools = []
    for i in range(4):
        a = math.pi / 4 + i * math.pi / 2
        u, v = P.STS_HORN_PCD / 2 * math.cos(a), P.STS_HORN_PCD / 2 * math.sin(a)
        if axis == "x":
            p = (face, center[1] + u, center[2] + v)
        elif axis == "y":
            p = (center[0] + u, face, center[2] + v)
        else:
            p = (center[0] + u, center[1] + v, face)
        q = tuple(p[k] - outward[k] * 1 for k in range(3))
        tools.append(cyl(q, outward, 2.3, depth))
    c = list(center)
    c["xyz".index(axis)] = face
    q = tuple(c[k] - outward[k] * 1 for k in range(3))
    tools.append(cyl(q, outward, 3.2, depth))  # horn centre screw
    hw("M2x8 screw (horn)", 4)
    return tools


def _clam_bolt(y, z, xr=(X0 - 30, X0 + 30), boss=10.0):
    """Boss and tools for one clamshell bolt along X: head on the -X half, nut on the +X half."""
    b = cyl_between("x", (y, z), X0 - 9, X0 + 9, boss)
    tools = [cyl_between("x", (y, z), xr[0], xr[1], P.M3),
             cyl_between("x", (y, z), xr[0], X0 - 6, P.M3_HEAD),
             _hex_x(X0 + 6, xr[1], y, z)]
    hw("M3x16 socket head + nut (clamshell)", 1)
    return b, tools


def _hex_x(x0, x1, y, z):
    h = hexagon(0, 0, 0, x1 - x0, P.NUT_AF)
    return h.rotate((0, 0, 0), (0, 1, 0), 90).translate((x0, y, z))


# ---------------------------------------------------------------- link 1: shoulder bracket (J1 out, J2 rear)

def shoulder() -> cq.Shape:
    disc, holes = _out("j1")
    plate, plate_holes, keep = _rear("j2")
    y0 = P.J1_FACE_Y + P.FL("shoulder_pitch")
    x1 = P.J2_REAR_X + P.PLATE
    arm = box(18.0, x1, y0, Y0 - P.RH("shoulder_roll") + 8, S - 26, S + 26)
    cheek = box(-20.0, 24.0, y0, y0 + P.PLATE, S - 26, S + 26)
    s = fuse(disc, plate, arm, cheek)
    pilots = [cyl_between("x", (y, z), x1 - P.PLATE - 1, x1 + 1, 2.6) for y, z in CAP_SCREWS]
    return cut(s, holes, plate_holes, keep, _rear("j1")[2], *pilots)


# Shoulder cap: a white shell over the roll drum, the Optimus / Figure shoulder. It rides on link 1. The arc
# stops 40 degrees past the top on the outboard side, so the clevis clears it at full shoulder roll.
CAP = dict(r_in=P.RH("shoulder_roll") + 4.0, r_out=P.RH("shoulder_roll") + 7.5, a0=-45.0, a1=40.0,
           x0=P.J2_FACE_X - 2.0, wall=(P.J2_REAR_X + P.PLATE + 0.5, P.J2_REAR_X + P.PLATE + 3.5))
CAP_SCREWS = [(Y0 + 26 * math.sin(math.radians(a)), S + 26 * math.cos(math.radians(a))) for a in (-20.0, 25.0)]


def shoulder_cap() -> cq.Shape:
    c = CAP
    shell = arc_shell("x", (0, Y0, S), c["r_in"], c["r_out"], c["a0"], c["a1"], c["x0"], c["wall"][1])
    end = arc_shell("x", (0, Y0, S), 20.0, c["r_out"], c["a0"], c["a1"], *c["wall"])
    s = fuse(shell, end)
    tools = [cyl_between("x", (y, z), c["wall"][0] - 1, c["wall"][1] + 1, P.M3) for y, z in CAP_SCREWS]
    hw("M3x10 thread-forming (shoulder cap)", len(CAP_SCREWS))
    return cut(s, *tools)


# ---------------------------------------------------------------- link 2: clevis (J2 out, J3 rear)

def clevis() -> cq.Shape:
    disc, holes = _out("j2")
    top, top_holes, keep = _rear("j3")
    x0 = P.J2_FACE_X - P.FL("shoulder_roll") - P.PLATE
    x1 = x0 + P.PLATE
    z_top = P.J3_REAR_Z + P.PLATE
    web = box(x0, x1, Y0 - 26, Y0 + 26, P.J3_REAR_Z, S)
    bridge = box(x0, -P.RH("upper_arm_yaw") + 6, Y0 - 26, Y0 + 26, P.J3_REAR_Z, z_top)
    s = fuse(disc, top, web, bridge)
    return cut(s, holes, top_holes, keep)


# ---------------------------------------------------------------- link 3: upper arm (J3 out, J4 rear)

def upper_arm() -> cq.Shape:
    disc, holes = _out("j3", d=P.ARM_TUBE_D)
    side, side_holes, keep = _rear("j4")
    d1 = J3_FACE_Z - P.FL("upper_arm_yaw")
    d0 = d1 - P.PLATE
    t0 = E + P.RH("elbow") + 3.0
    tube = tube_between("z", (X0, Y0), t0, d0 + 0.5, P.ARM_TUBE_D, P.ARM_TUBE_D - 6)
    y0 = J4_FACE_Y - C.length(P.ACT["elbow"]) - P.PLATE
    y1 = y0 + P.PLATE
    web = box(X0 - 26, X0 + 26, y0, y1, E, t0 + 6)
    ring = tube_between("z", (X0, Y0), t0, t0 + 6, P.ARM_TUBE_D, P.ARM_TUBE_D - 16).intersect(box(-500, 500, y0, Y0 + 20, 0, 3000))
    s = fuse(disc, tube, web, ring, side)
    s = cut(s, holes, side_holes, keep)
    return cut(s, cyl((X0, Y0, d0 - 1), "z", 16, 10))  # cable pass from the clevis


# ---------------------------------------------------------------- link 4a: elbow (J4 out to the forearm flange)

ELBOW_FLANGE = (E - 70.0, E - 64.0)


def elbow() -> cq.Shape:
    disc, holes = _out("j4")
    y0 = J4_FACE_Y + P.FL("elbow")
    y1 = y0 + P.PLATE
    plate = box(X0 - 22, X0 + 22, y0, y1, ELBOW_FLANGE[1], E)
    bridge = box(X0 - 22, X0 + 22, Y0 - 26, y1, ELBOW_FLANGE[1], ELBOW_FLANGE[1] + 10)
    flange = cyl_between("z", (X0, Y0), ELBOW_FLANGE[1] - 0.01, ELBOW_FLANGE[1] + 10, 54)
    s = fuse(disc, plate, bridge, flange)
    tools = [holes]
    for x, y in _forearm_bolts():
        tools.append(cyl((x, y, ELBOW_FLANGE[1] - 1), "z", P.M3, 20))
        tools.append(hexagon(x, y, ELBOW_FLANGE[1] + 6, ELBOW_FLANGE[1] + 11, P.NUT_AF))
    tools.append(cyl((X0, Y0, ELBOW_FLANGE[1] - 1), "z", 18, 20))  # cable pass
    hw("M3x16 socket head + nut (elbow flange)", 4)
    return cut(s, *tools)


def _forearm_bolts():
    return [(X0 + 19 * math.cos(a), Y0 + 19 * math.sin(a)) for a in (math.pi / 4, 3 * math.pi / 4, 5 * math.pi / 4, 7 * math.pi / 4)]


# ---------------------------------------------------------------- link 4b: forearm, clamshell, holds J5

J5_BODY = dict(x=(X0 - P.STS_W / 2, X0 + P.STS_W / 2), y=(Y0 - 18.5, Y0 + 16.5), z=(W - P.STS_SHAFT_FROM_END, W - P.STS_SHAFT_FROM_END + P.STS_L))


def forearm() -> cq.Shape:
    f0, f1 = ELBOW_FLANGE
    r = P.FOREARM_TUBE_D / 2
    flange = cyl_between("z", (X0, Y0), f0, f1, 54)
    tube = cyl_between("z", (X0, Y0), W, f0 + 0.5, P.FOREARM_TUBE_D)
    end = cyl_between("y", (X0, W), Y0 - r, Y0 + r, P.FOREARM_TUBE_D)
    s = fuse(flange, tube, end)
    jb = J5_BODY
    tools = [cyl_between("z", (X0, Y0), jb["z"][1] - 1, f0 - 3, P.FOREARM_TUBE_D - 6),
             box(jb["x"][0] - 0.3, jb["x"][1] + 0.3, jb["y"][0] - 0.3, jb["y"][1] + 0.3, jb["z"][0] - 0.3, jb["z"][1] + 0.3),
             cyl_between("y", (X0, W), jb["y"][1] - 1, Y0 + r + 1, 28),  # horn window
             cyl_between("y", (X0, W), Y0 - r - 1, Y0 - r + 6, P.M3_INSERT),  # idler insert
             cyl((X0, Y0, f0 - 6), "z", 18, 16)]
    for x, y in _forearm_bolts():
        tools.append(cyl((x, y, f0 - 10), "z", P.M3, 30))
        tools.append(cyl((x, y, f0 - 10), "z", P.M3_HEAD, 10 + 0.01))
    adds = []
    for y, z in ((Y0 - 20, f0 - 18), (Y0 + 20, f0 - 18), (Y0 - 19, jb["z"][1] + 9), (Y0 + 19, jb["z"][1] + 9)):
        b, t = _clam_bolt(y, z)
        adds.append(b)
        tools += t
    s = fuse(s, *adds)
    hw("M3 heat-set insert", 1)
    return cut(s, *tools)


# ---------------------------------------------------------------- link 5: wrist clevis (J5 out, holds J6)

def _rrect_y(x0, x1, y0, y1, z0, z1, r) -> cq.Shape:
    """Rounded rectangle in XZ, extruded along Y. This is the profile seen through the cheek ring."""
    x0, x1 = sorted((float(x0), float(x1)))
    y0, y1 = sorted((float(y0), float(y1)))
    z0, z1 = sorted((float(z0), float(z1)))
    lx, lz = x1 - x0, z1 - z0
    r = min(r, lx / 2 - 0.01, lz / 2 - 0.01)
    # The XZ plane normal is -Y, so start at y1 and extrude toward -Y down to y0.
    wp = (
        cq.Workplane("XZ")
        .workplane(offset=-y1)
        .center((x0 + x1) / 2, (z0 + z1) / 2)
        .sketch()
        .rect(lx, lz)
        .vertices()
        .fillet(r)
        .finalize()
        .extrude(y1 - y0)
    )
    return wp.val()


def wrist() -> cq.Shape:
    """J5 clevis. The knuckle stops 3 mm outside the forearm pitch sweep so the cheeks stay round."""
    r = P.FOREARM_TUBE_D / 2
    ya0, ya1 = Y0 + r + 1, Y0 + r + 6  # horn cheek
    yb0, yb1 = Y0 - r - 6, Y0 - r - 1  # idler cheek
    j6x0 = X0 - P.STS_SHAFT_FROM_END
    sx0, sx1 = j6x0 - 3, j6x0 + P.STS_L + 3
    sy0, sy1 = Y0 - P.STS_W / 2 - 3, Y0 + P.STS_W / 2 + 3
    # Servo housing. Rounded in XZ (the ring view) and in XY (the back view).
    sleeve = _rrect_y(sx0, sx1, sy0, sy1, J6_BODY_Z[0] + 3, W - 36, 8).intersect(
        rrect((sx0 + sx1) / 2, Y0, J6_BODY_Z[0] + 3, W - 36, sx1 - sx0, sy1 - sy0, 6))
    # Round knuckle under the cheeks. Crown is 29 mm below the pitch axis; the tube radius is 26.
    knuckle = cyl_between("y", (X0, W - 44), yb0, ya1, 30)
    parts = [sleeve, knuckle]
    for y0, y1 in ((ya0, ya1), (yb0, yb1)):
        parts.append(cyl_between("y", (X0, W), y0, y1, 40))
        parts.append(_rrect_y(X0 - 7, X0 + 7, y0, y1, W - 46, W - 6, 5))
    parts.append(cyl_between("y", (X0, W), J5_BODY["y"][1] + 4.3, ya0 + 0.5, 21))  # horn boss into the window
    s = fuse(*parts)
    tools = [box(j6x0 - 0.3, j6x0 + P.STS_L + 0.3, Y0 - P.STS_W / 2 - 0.3, Y0 + P.STS_W / 2 + 0.3, J6_BODY_Z[0] - 1, J6_BODY_Z[1] + 0.3),
             cyl_between("y", (X0, W), yb0 - 1, yb1 + 1, P.M3)]
    tools += _horn_holes((X0, 0, W), "y", J5_BODY["y"][1] + 4.3, (0, 1, 0), depth=12)
    hw("M3x12 shoulder screw (idler)", 1)
    return cut(s, *tools)


# ---------------------------------------------------------------- link 6: palm and parallel gripper (J6 out, holds J7)
#
# J7 points its horn down. A printed 16-tooth module-1.5 pinion on the horn drives two racks that slide in
# channels in the palm, in opposite directions, so the two fingers open symmetrically about the arm axis.
# Pitch radius 12 mm: 40 mm of finger travel per side is 191 degrees of servo.

GEAR_M = 1.5
GEAR_Z = 16
GEAR_R = GEAR_M * GEAR_Z / 2  # 12
BACKLASH = 0.2
J7_BODY_Z = (J6_HORN_Z - 6 - P.STS_H, J6_HORN_Z - 6)  # servo body, shaft down at the arm axis
J7_HORN_Z = (J7_BODY_Z[0] - 4, J7_BODY_Z[0])
PINION_Z = (J7_HORN_Z[0] - 8, J7_HORN_Z[0])
RACK_Z = (PINION_Z[0] - 0.0, PINION_Z[1])
HOUSING_Z = (PINION_Z[0] - 4.5, J7_BODY_Z[0] - 1)
FLOOR_Z = (HOUSING_Z[0], PINION_Z[0] - 0.5)
HOUSING_Y = 55.0
FINGER_T = 8.0
PAD_T = 3.0
GRIP_TRAVEL = 40.0  # mm per finger
HAND = W - (PINION_Z[0] - 60.0)  # wrist axis to fingertip
TIP = W - HAND
FINGER_TOP = HOUSING_Z[0] - 1.0
RACK_X0 = GEAR_R + BACKLASH - GEAR_M  # tooth tips, from the axis
RACK_X1 = GEAR_R + BACKLASH + 1.25 * GEAR_M + 5.0  # back of the rack body
WRIST_CAM_X = X0 - 25.2  # USB camera board on the back of the palm, looking at the fingertips


def _pinion_profile(r_tip, r_root, r_pitch, n, z0, z1):
    s_p = math.pi * GEAR_M / 2
    tan20 = math.tan(math.radians(20))
    w_tip = max(s_p - 2 * (r_tip - r_pitch) * tan20, 0.6)
    w_root = s_p + 2 * (r_pitch - r_root) * tan20
    pts = []
    step = 2 * math.pi / n
    for i in range(n):
        c = i * step
        for r, w, sgn in ((r_root, w_root, -1), (r_tip, w_tip, -1), (r_tip, w_tip, 1), (r_root, w_root, 1)):
            a = c + sgn * (w / 2) / r
            pts.append((r * math.cos(a), r * math.sin(a)))
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()


def pinion() -> cq.Shape:
    r_tip, r_root = GEAR_R + GEAR_M, GEAR_R - 1.25 * GEAR_M
    s = _pinion_profile(r_tip, r_root, GEAR_R, GEAR_Z, *PINION_Z).translate((X0, Y0, 0))
    s = fuse(s, cyl((X0, Y0, PINION_Z[1] - 2), "z", 2 * r_root, 2))
    tools = _horn_holes((X0, Y0, 0), "z", PINION_Z[1], (0, 0, -1), depth=10)
    return cut(s, *tools)


def _rack(sign, y0, y1):
    """Rack on the +x (sign=1) or -x side of the pinion, teeth facing the axis, between y0 and y1 at closed."""
    p = math.pi * GEAR_M
    tan20 = math.tan(math.radians(20))
    s_p = p / 2
    xa = GEAR_R + BACKLASH  # pitch line
    tip, root = xa - GEAR_M, xa + 1.25 * GEAR_M
    w_tip = s_p - 2 * GEAR_M * tan20
    w_root = s_p + 2 * 1.25 * GEAR_M * tan20
    body = box(sign * root, sign * RACK_X1, y0, y1, *RACK_Z)
    teeth = []
    k0 = math.floor((y0 - Y0) / p) - 1
    k1 = math.ceil((y1 - Y0) / p) + 1
    for k in range(k0, k1 + 1):
        yc = Y0 + (k + 0.5) * p  # gaps centred on Y0, where the pinion has a tooth
        pts = [(sign * root, yc - w_root / 2), (sign * tip, yc - w_tip / 2), (sign * tip, yc + w_tip / 2), (sign * root, yc + w_root / 2)]
        teeth.append(cq.Workplane("XY").workplane(offset=RACK_Z[0]).polyline(pts).close().extrude(RACK_Z[1] - RACK_Z[0]).val())
    s = fuse(body, *teeth).intersect(box(-60, 60, y0, y1, RACK_Z[0], RACK_Z[1]))
    return s.translate((X0, 0, 0))


def finger(sign) -> cq.Shape:
    """Rack + drop bracket + finger. sign=+1 is the finger on the +y side (its rack is on the +x side)."""
    if sign > 0:
        rack = _rack(1, Y0 - 45, Y0 + 25)
        y0, y1 = Y0 + PAD_T, Y0 + PAD_T + FINGER_T
        bx0, bx1 = X0 + RACK_X1 - 5.0, X0 + RACK_X1
    else:
        rack = _rack(-1, Y0 - 25, Y0 + 45)
        y0, y1 = Y0 - PAD_T - FINGER_T, Y0 - PAD_T
        bx0, bx1 = X0 - RACK_X1, X0 - RACK_X1 + 5.0
    drop = box(bx0, bx1, y0, y1, FINGER_TOP - 8, RACK_Z[1])
    top = box(min(X0 - 12, bx0), max(X0 + 12, bx1), y0, y1, FINGER_TOP - 8, FINGER_TOP)
    blade = rrect(X0, (y0 + y1) / 2, TIP, FINGER_TOP - 7, 24, y1 - y0, 2.0, chamfer_bot=1.2)
    s = fuse(rack, drop, top, blade)
    face = y0 if sign > 0 else y1
    tools = []
    for z in (TIP + 12, TIP + 32):
        tools.append(cyl_between("y", (X0, z), face - 5, face + 5, 2.6))
    return cut(s, *tools)


def palm() -> cq.Shape:
    top0, top1 = J6_HORN_Z - 5, J6_HORN_Z
    disc = cyl_between("z", (X0, Y0), top0, top1, 32)
    sx0, sx1 = X0 - P.STS_SHAFT_FROM_END, X0 - P.STS_SHAFT_FROM_END + P.STS_L
    sleeve = rrect((sx0 + sx1) / 2, Y0, HOUSING_Z[1] - 0.01, top0 + 0.5, sx1 - sx0 + 6, P.STS_W + 6, 4)
    housing = rrect(X0, Y0, HOUSING_Z[0], HOUSING_Z[1], 50, 2 * HOUSING_Y, 10, chamfer_bot=1.2)
    zcam = (HOUSING_Z[0] + HOUSING_Z[1]) / 2
    # Bezel covers the camera board. A shroud covers the lens holder. Both open on +Y so the camera slides in.
    bx0, bx1 = WRIST_CAM_X - 4.6, WRIST_CAM_X + 3.0
    bezel = rrect((bx0 + bx1) / 2, Y0, zcam - 19.0, zcam + 18.5, bx1 - bx0, 38.0, 4)
    sxh0, sxh1 = WRIST_CAM_X - 11.4, WRIST_CAM_X - 2.0
    shroud = rrect((sxh0 + sxh1) / 2, Y0, zcam - 18.5, zcam + 1.0, sxh1 - sxh0, 20.0, 3)
    s = fuse(disc, sleeve, housing, bezel, shroud)
    tools = [box(sx0 - 0.3, sx1 + 0.3, Y0 - P.STS_W / 2 - 0.3, Y0 + P.STS_W / 2 + 0.3, J7_BODY_Z[0] - 0.01, J7_BODY_Z[1] + 0.3),
             cyl((X0, Y0, PINION_Z[0] - 1), "z", 2 * (GEAR_R + GEAR_M) + 2, J7_BODY_Z[0] - PINION_Z[0] + 1.5)]
    for sgn in (1, -1):
        xa, xb = sorted((sgn * (RACK_X0 - 0.6), sgn * (RACK_X1 + 0.6)))
        tools.append(box(X0 + xa, X0 + xb, Y0 - HOUSING_Y - 1, Y0 + HOUSING_Y + 1, RACK_Z[0] - 0.4, RACK_Z[1] + 0.4))
        fa, fb = sorted((sgn * (RACK_X1 - 5.6), sgn * (RACK_X1 + 0.6)))
        tools.append(box(X0 + fa, X0 + fb, Y0 - HOUSING_Y - 1, Y0 + HOUSING_Y + 1, FLOOR_Z[0] - 1, RACK_Z[0]))
    tools += _horn_holes((X0, Y0, 0), "z", top1, (0, 0, -1), depth=10)
    # Board slot, 0.6 mm clearance, through the +Y face. The -X wall stays so the PCB is covered.
    tools.append(box(WRIST_CAM_X - 2.2, WRIST_CAM_X + 0.6, Y0 - 16.6, Y0 + 22.0, zcam - 16.6, zcam + 16.6))
    # Holder cavity inside the shroud, also through +Y. Stops 0.4 mm short of the holder.
    tools.append(box(WRIST_CAM_X - 9.0, WRIST_CAM_X - 1.2, Y0 - 7.8, Y0 + 22.0, zcam - 16.2, zcam - 0.2))
    tools.append(cyl((WRIST_CAM_X - 5.1, Y0, zcam - 22), "z", 6.6, 8))  # aperture over the Ø6 lens
    for dy in (-12.0, 12.0):  # M2 thread-forming through the bezel, head on the back
        tools.append(cyl_between("x", (Y0 + dy, zcam), bx0 - 1, WRIST_CAM_X + 6, 1.8))
        tools.append(cyl_between("x", (Y0 + dy, zcam), bx0 - 0.2, bx0 + 1.4, 4.4))
    hw("M2x6 thread-forming (wrist camera)", 2)
    return cut(s, *tools)


def pad(sign) -> cq.Shape:
    """TPU finger pad."""
    y0, y1 = (Y0 + 0.0, Y0 + PAD_T) if sign > 0 else (Y0 - PAD_T, Y0 - 0.0)
    s = box(X0 - 12, X0 + 12, y0, y1, TIP, TIP + 44)
    tools = [cyl_between("y", (X0, z), y0 - 1, y1 + 1, 3.2) for z in (TIP + 12, TIP + 32)]
    for z in (TIP + 6, TIP + 16, TIP + 26, TIP + 36):  # grip ridges
        tools.append(box(X0 - 13, X0 + 13, (y1 - 0.8) if sign > 0 else (y0 - 0.2), (y1 + 0.2) if sign > 0 else (y0 + 0.8), z - 1, z + 1))
    hw("M2.5x8 screw (finger pad)", 2)
    return cut(s, *tools)


# ---------------------------------------------------------------- assembly

LINKS = ["link1", "link2", "link3", "link4", "link5", "link6", "link7"]


def _mirror(s):
    return s.mirror("XZ", (0, 0, 0))


def _turn(shape):
    """The hand turn: about the forearm axis (x = X0, y = Y0)."""
    return shape.rotate((X0, Y0, 0), (X0, Y0, 1), HAND_TURN)


HAND_LINKS = {"link6", "link7", "link8"}


def parts(side: str) -> list[Part]:
    m = (lambda s: s) if side == "l" else _mirror
    out = []
    lk = lambda n: f"{side}_{n}"  # noqa: E731

    def add(name, solid, link, **kw):
        if link in HAND_LINKS:
            solid = _turn(solid)
        out.append(Part(f"{name}_{side}", m(solid), lk(link), "arm", **kw))

    add("shoulder", shoulder(), "link1", color="frame", note="J1 output to the J2 cap. Screw it to J1 before J2 goes on.")
    add("clevis", clevis(), "link2", color="frame", note="J2 output, holds the J3 cap.")
    add("shoulder_cap", shoulder_cap(), "link1", color="shell", walls=3, infill=15,
        note="White cover over the roll drum. Two screws into the shoulder bracket's front plate.")
    add("upper_arm", upper_arm(), "link3", color="shell", note="J3 output, tube, J4 cap on the inboard cheek.")
    add("elbow", elbow(), "link4", color="frame", note="J4 output to the forearm flange.")
    fa = forearm()
    add("forearm_a", split_one(fa, box(-500, X0, -500, 500, -500, 2000), "forearm_a"), "link4", color="shell")
    add("forearm_b", split_one(fa, box(X0, 500, -500, 500, -500, 2000), "forearm_b"), "link4", color="shell")
    add("wrist", wrist(), "link5", color="dark", note="J5 horn and idler, holds J6. Rounded neck clears the forearm sweep.")
    add("palm", palm(), "link6", color="dark", note="J6 horn on top, J7 inside, rack channels underneath, camera hood on the back.")
    add("pinion", pinion(), "link6", color="frame", note="16T module 1.5 on the J7 horn. 100% infill.")
    add("finger_a", finger(1), "link7", color="dark", note="Rack, drop and rounded finger. Slides in from the +y end.")
    add("finger_b", finger(-1), "link8", color="dark", note="Rack, drop and rounded finger. Slides in from the -y end.")
    add("pad_a", pad(1), "link7", color="rubber", material="TPU", note="TPU 95A.")
    add("pad_b", pad(-1), "link8", color="rubber", material="TPU", note="TPU 95A.")
    out += cy_instances(side)[0]
    return out


def bought(side: str) -> list[Bought]:
    import vendor as V

    m = (lambda s: s) if side == "l" else _mirror
    out = []

    def add(name, pieces, link, kind, mass, key):
        t = _turn if link in HAND_LINKS else (lambda s: s)
        mirrored = [(sfx, m(t(shp)), look) for sfx, shp, look in pieces]
        out.extend(V.boughts(f"{name}_{side}", mirrored, f"{side}_{link}", "arm", kind, mass, key))

    out.extend(cy_instances(side)[1])
    j5 = [(sfx, shp, "alu" if not sfx else look) for sfx, shp, look in V.sts3215()]  # STS3250: same case, aluminium middle
    add("j5", V.place(j5, (X0, J5_BODY["y"][1], W), xdir=(0, 0, 1), zdir=(0, 1, 0)), "link4", "actuator", 75.0, "sts3250")
    add("j6", V.place(V.sts3215(), (X0, Y0, J6_BODY_Z[0]), xdir=(1, 0, 0), zdir=(0, 0, -1)), "link5", "actuator", P.STS_MASS, "sts3215")
    add("j7", V.place(V.sts3215(), (X0, Y0, J7_BODY_Z[0]), xdir=(1, 0, 0), zdir=(0, 0, -1)), "link6", "actuator", P.STS_MASS, "sts3215")
    add("wrist_cam", V.place(V.usb_cam(), (WRIST_CAM_X, Y0, (HOUSING_Z[0] + HOUSING_Z[1]) / 2), xdir=(-1, 0, 0), zdir=(0, 0, 1)),
        "link6", "electronics", 15, "wristcam")
    return out


def cy_instances(side: str):
    """Cycloid drives J2..J4 of one arm: (parts, boughts). J1 lives in the torso (body.actuators)."""
    parts, buys = [], []
    links = {"j2": ("link1", "link2"), "j3": ("link2", "link3"), "j4": ("link3", "link4")}
    for j, (o, z) in CY.items():
        if j == "j1":
            continue
        if side == "r":
            o, z = (o[0], -o[1], o[2]), (z[0], -z[1], z[2])
        pa, ch = links[j]
        p, b = C.instance(f"act_{side}_{CY_JOINT[j]}", P.ACT[CY_JOINT[j]], o, z, _xdir(z), f"{side}_{pa}", f"{side}_{ch}", "arm")
        parts += p
        buys += b
    return parts, buys


def _mir_axis(a):
    return (-a[0], a[1], -a[2])


def joints(side: str) -> list[Joint]:
    sy = 1 if side == "l" else -1
    L = P.LIMITS
    raw = [
        ("shoulder_pitch", "torso", "link1", (X0, P.J1_FACE_Y, S), (0, 1, 0), P.ACT["shoulder_pitch"]),
        ("shoulder_roll", "link1", "link2", (X0, Y0, S), (1, 0, 0), P.ACT["shoulder_roll"]),
        ("upper_arm_yaw", "link2", "link3", (X0, Y0, J3_FACE_Z), (0, 0, 1), P.ACT["upper_arm_yaw"]),
        ("elbow", "link3", "link4", (X0, Y0, E), (0, 1, 0), P.ACT["elbow"]),
        ("wrist_pitch", "link4", "link5", (X0, Y0, W), (0, 1, 0), "sts3250"),
        ("wrist_roll", "link5", "link6", (X0, Y0, J6_HORN_Z), (0, 0, 1), "sts3215"),
    ]
    out = []
    for name, parent, child, anchor, axis, act in raw:
        pa = parent if parent == "torso" else f"{side}_{parent}"
        an = (anchor[0], sy * anchor[1], anchor[2])
        ax = axis if sy > 0 else _mir_axis(axis)
        out.append(Joint(f"{side}_{name}", "hinge", pa, f"{side}_{child}", an, ax, L[name], act))
    # parallel gripper: two slides, the second mirrors the first (they share one pinion)
    # The hand is turned HAND_TURN about the forearm axis, so the jaws that opened along y now open along x.
    c, sn = math.cos(math.radians(HAND_TURN)), math.sin(math.radians(HAND_TURN))
    ax = (-sn * 1.0, c * 1.0, 0.0)  # +y turned
    ax = (round(ax[0], 9), round(sy * ax[1], 9), 0.0)
    g = (X0, sy * Y0, RACK_Z[0])
    out.append(Joint(f"{side}_gripper", "slide", f"{side}_link6", f"{side}_link7", g, ax, L["gripper"], "sts3215g"))
    out.append(Joint(f"{side}_gripper_b", "slide", f"{side}_link6", f"{side}_link8", g, (-ax[0], -ax[1], 0.0), L["gripper"], "sts3215g",
                     mimic=f"{side}_gripper"))
    return out

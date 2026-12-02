"""Bob v3 Legged lower body, revision C: an anatomical hip, lofted limbs, slim ankles.

Layout (left leg, right is the mirror):
  * Hip yaw (M) stands upright inside the waist. Hip roll (L) lies fore-aft
    behind the hip, inside a rounded glute shell. Hip pitch (L) sits inside the
    thigh's hip hub. Yaw and roll axes cross; yaw and pitch axes cross.
  * The knee (M) and both ankle drives (2 x M) are moved up the limb, next to
    the hip, and drive the knee and a 2-DOF parallel ankle through rods inside
    the shells. The knee and ankle are only slim bearing hubs, so the limbs
    taper hard: thick near the hip, slim at the knee and ankle.
  * Shells are single lofted solids (superellipse sections), 2.4 mm PETG walls,
    matte light grey; hubs and joints are dark; a thin lime ring per knee/hip.
  * No battery in the lower body: one 360 Wh 10S2P 21700 pack lives inside the
    chest (torso cavity), flush. The waist holds the power board, lidar, IMU,
    e-stop, main switch and charge port.

Proportions: thigh 236 mm, shin 236 mm, hip at 552 mm, ankle at 80 mm.
"""

from __future__ import annotations

import math

import cadquery as cq

import params as P
from lib import Bought, Joint, Part, box, cut, cyl, cyl_between, fuse, hw, rrect

STANDING_LIFT_M = 0.535  # taller abdomen: hip-to-shoulder ~30% of height
STANDING_LIFT_MM = STANDING_LIFT_M * 1000.0

PELVIS_TOP = P.SHOULDER_Z0 + STANDING_LIFT_MM - P.TORSO_BELOW  # 740
HIP_X = P.SHOULDER_X  # 9
HIP_Y = 76.0

ANKLE_Z = 80.0
SHANK = 236.0  # Rev E: legs 47% of height, torso 33% (W: legs too long, torso too small)
THIGH = 236.0
KNEE_Z = ANKLE_Z + SHANK          # 330
HIP_PITCH_Z = KNEE_Z + THIGH      # 592
HIP_Z = HIP_PITCH_Z
ROLL_Z = HIP_PITCH_Z + 55.0       # 647, roll axis (crosses the yaw axis)
YAW_Z = HIP_PITCH_Z + 80.0                     # yaw output face (axis is vertical through the leg line)
PELVIS_BOT = HIP_PITCH_Z + 102.0  # waist/abdomen grows 40 mm taller
HZ = HIP_PITCH_Z - 592.0  # hip-region parts were drawn at a 592 mm hip

FOOT_L = 182.0  # Rev E: ~15% of height (was 200)
FOOT_BACK = 46.0
FOOT_W = 84.0
FOOT_H = 12.0
PAD_H = 5.0

WALL = 2.4
D_HIP_HUB = 88.0
D_KNEE_HUB = 62.0
D_ANKLE = 54.0
RING_T = 1.0

# can positions (centres of the moved drives)
KNEE_CAN_Z = KNEE_Z + 150.0
ANK_CAN_Z = (242.0, 158.0)
ANK_CAN_X = HIP_X - 8.0
ROLL_CAN_X0 = HIP_X - 58.0        # roll can output face (M drive, housing behind it)

LIMITS = {
    "hip_yaw": (-0.70, 0.70),
    "hip_roll": (-0.15, 0.55),  # adduction stops before the legs cross
    "hip_pitch": (-1.60, 0.60),  # deep squat and stairs need ~-1.2 flexion
    "knee": (0.0, 1.75),  # Rev E: shorter thigh; past ~1.8 rad the thigh shell meets the ankle-pitch drive
    "ankle_pitch": (-0.70, 0.70),
    "ankle_roll": (-0.35, 0.35),
}

HOME = {
    "hip_yaw": 0.0,
    "hip_roll": 0.03,
    "hip_pitch": -0.14,
    "knee": 0.28,
    "ankle_pitch": -0.14,
    "ankle_roll": 0.0,
}


# ---------------------------------------------------------------- loft helpers

def ring(cx, cy, z, a, b, n=2.3, bh=None, N=48):
    """Closed superellipse section at height z. a = half depth (x), b = half width (y).
    bh: half width at the back (x < cx); b at the front, blended (egg shapes)."""
    pts = []
    for i in range(N):
        t = 2 * math.pi * i / N
        c, s = math.cos(t), math.sin(t)
        bb = b if bh is None else 0.5 * (b + bh) + 0.5 * (b - bh) * c
        x = cx + a * math.copysign(abs(c) ** (2 / n), c)
        y = cy + bb * math.copysign(abs(s) ** (2 / n), s)
        pts.append(cq.Vector(x, y, z))
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)])


def loft(secs, cy, n=2.3):
    """secs: [(z, cx, a, b[, n[, bh]])] bottom to top."""
    ws = [ring(s[1], cy, s[0], s[2], s[3], s[4] if len(s) > 4 and s[4] else n, s[5] if len(s) > 5 else None) for s in secs]
    return cq.Solid.makeLoft(ws, False)


def hollow(secs, cy, wall=WALL, n=2.3, extend=(2.0, 2.0)):
    """Thin-wall shell: outer loft minus an inner loft offset by `wall`; inner open past both ends."""
    outer = loft(secs, cy, n)
    inner = []
    for i, s in enumerate(secs):
        z = s[0] - extend[0] if i == 0 else (s[0] + extend[1] if i == len(secs) - 1 else s[0])
        inner.append((z, s[1], max(s[2] - wall, 2), max(s[3] - wall, 2)) + tuple(s[4:5]) + ((max(s[5] - wall, 2),) if len(s) > 5 else ()))
    return cut(outer, loft(inner, cy, n))


def ball(x, y, z, d):
    return cq.Solid.makeSphere(d / 2.0, cq.Vector(x, y, z), angleDegrees1=-90, angleDegrees2=90)


def tube_y(x, z, y0, y1, d, din):
    return cut(cyl_between("y", (x, z), y0, y1, d), cyl_between("y", (x, z), y0 - 1, y1 + 1, din))


def _fillet(s, r):
    try:
        out = s.edges().fillet(r)
        return out if out.isValid() and out.Volume() > 1 else s
    except Exception:  # noqa: BLE001
        return s


def _mirr(s):
    return s.mirror("XZ", (0, 0, 0))


def _cap_bolts():
    b = P.CAP_BOLT
    return [(P.COL_X + sx * b, sy * b) for sx in (1, -1) for sy in (1, -1)]


def _thin_ring_y(x, y, z, d):
    """Lime accent: a 1 mm ring proud of a hub's outer face."""
    return cut(cyl_between("y", (x, z), y, y + RING_T, d), cyl_between("y", (x, z), y - 1, y + RING_T + 1, d - 3.0))


# ---------------------------------------------------------------- waist (base link)

def waist() -> cq.Solid:
    """Smooth lofted waist from the chest down over the two hip-yaw drives. No box, no pack."""
    cx = 0.0
    # Rev E: pelvis band is deeper at the back (rear x -100) so the hip-roll drives sit inside one rounded pelvis, no box behind
    secs = [
        (PELVIS_BOT, cx - 11, 75, 104, None, 98),
        (PELVIS_BOT + 6, cx - 13, 83, 120, None, 114),
        (PELVIS_BOT + 30, cx - 15, 85, 121),  # pelvis band: hip-yaw drives, lidar, switch, charge port
        (PELVIS_BOT + 50, cx - 15, 71, 92, 2.5),
        (PELVIS_BOT + 68, cx - 10, 58, 70, 2.4),  # Rev E: thin tummy, 140 x 116 mm
        (PELVIS_TOP - 14, cx - 9, 61, 74, 2.4),
        (PELVIS_TOP, cx - 8, 64, 78, 2.4),  # meets the chest bottom section
    ]
    outer = loft(secs, 0.0, n=2.6)
    inner_secs = []
    for i, sc in enumerate(secs):
        z, cxx, aa, bb = sc[0], sc[1], sc[2], sc[3]
        rest = list(sc[4:])
        if i == 0:
            z = z + WALL
        if len(rest) >= 2 and rest[1] is not None:
            rest[1] = rest[1] - 2.4
        inner_secs.append((z, cxx, aa - 2.4, bb - 2.4, *rest))
    inner_secs[-1] = (PELVIS_TOP + 2,) + inner_secs[-1][1:]
    inner = loft(inner_secs, 0.0, n=2.6)
    body = cut(outer, inner)
    for sy in (1, -1):  # yaw drive clearance through the floor
        body = cut(body, cyl_between("z", (HIP_X, sy * HIP_Y), PELVIS_BOT - 2, PELVIS_BOT + 30, 85.0))
    # torso mate ring + column-cap M5 square
    # lidar window (front), e-stop / switch / charge (rear), all flush
    body = cut(body, box(22, 72, -44, 44, PELVIS_BOT + 24, PELVIS_BOT + 36))  # lidar scan slot
    body = cut(body, cyl((-82, 0, PELVIS_TOP - 30), "x", 42.0, 26))  # e-stop pocket
    body = cut(body, box(-57, -35, 96, 112, PELVIS_BOT + 7, PELVIS_BOT + 25))   # main rocker, left flank
    body = cut(body, cyl((-46, -112, PELVIS_BOT + 14), "y", 17.0, 16))  # charge port, right flank
    # Rev E: 247 mm wide, so it prints as two halves split at y = 0. Seam ribs inside the
    # wall (clipped to the outer skin) bolt the halves with M3 x 10 and nyloc nuts.
    for x0, x1, z0, z1 in ((54.0, 72.0, PELVIS_BOT + 6, PELVIS_BOT + 18),
                           (37.0, 54.0, PELVIS_TOP - 32, PELVIS_TOP - 12),
                           (-99.0, -80.0, PELVIS_BOT + 30, PELVIS_BOT + 46)):
        rib = box(x0, x1, -4.0, 4.0, z0, z1).intersect(outer)
        body = body.fuse(rib).clean()
        xm = (x0 + x1) / 2 - (3.0 if x0 > 0 else -3.0)
        body = cut(body, cyl_between("y", (xm, (z0 + z1) / 2), -6.0, 6.0, P.M3))
    hw("M3 heat-set insert", 10)
    hw("M3x10 socket head + nyloc (waist halves)", 3)
    return body


def waist_mate() -> cq.Solid:
    """Perimeter lip in the top of the waist; eight M4 up into heat-set inserts in the chest floor."""
    t = PELVIS_TOP
    m = cut(loft([(t - 6, -8.0, 61.4, 75.4), (t, -8.0, 61.4, 75.4)], 0.0, n=2.4),
            loft([(t - 7, -8.0, 54.0, 68.0), (t + 1, -8.0, 54.0, 68.0)], 0.0, n=2.4))
    hw("M4x12 socket head (chest to waist)", 8)
    hw("M4 heat-set insert (chest floor)", 8)
    return m


def yaw_sleeve(side) -> cq.Solid:
    """Dark collar round the hip-yaw drive, under the waist (base link, static)."""
    y = HIP_Y
    s = cut(cyl_between("z", (HIP_X, y), (669.0 + HZ), PELVIS_BOT + 3, 92.0),
            cyl_between("z", (HIP_X, y), (660.0 + HZ), PELVIS_BOT + 10, 84.0))
    return s


# ---------------------------------------------------------------- hip (hip_yaw / hip_roll links)

def yaw_plate() -> cq.Solid:
    """hip_yaw link: output disc under the yaw drive, bridged outboard to the glute (PETG-CF)."""
    y = HIP_Y
    p = cyl_between("z", (HIP_X, y), (662.0 + HZ), (668.0 + HZ), 86.0)
    bridge = box(ROLL_CAN_X0 + 4, HIP_X - 30, y + 24, y + 45, (662.0 + HZ), (668.0 + HZ))
    hw("M4x10 socket head (yaw plate)", 8)
    return fuse(p, bridge)


def _xloft(stations, y, z):
    ws = [cq.Wire.makeCircle(r, cq.Vector(x, y, z), cq.Vector(-1, 0, 0)) for x, r in stations]
    return cq.Solid.makeLoft(ws, False)


def glute() -> cq.Solid:
    """hip_yaw link: rounded skin over the hip-roll drive, behind the hip. Turns with the yaw."""
    y = HIP_Y
    xf = ROLL_CAN_X0 - 4.0
    st = [(xf, 44.0), (xf - 30, 45.0), (xf - 44, 42.0), (xf - 52, 34.0), (xf - 56, 22.0)]
    body = _xloft(st, y, ROLL_Z)
    body = cut(body, _xloft([(xf + 1, 41.6), (xf - 30, 42.6), (xf - 44, 39.6), (xf - 51, 31.6), (xf - 53.5, 19.6)], y, ROLL_Z))
    body = cut(body, box(-300, 300, -300, 300, (668.0 + HZ) - 0.5, 900))  # under the yaw plate line
    body = cut(body, cyl_between("z", (HIP_X, y), (600 + HZ), (700 + HZ), 98.0))  # clear of the yaw collar
    return body


def roll_bracket() -> cq.Solid:
    """hip_roll link: L bracket from the roll output (behind) to the pitch output (inboard), PETG-CF."""
    y = HIP_Y
    xb = ROLL_CAN_X0 + 4.0
    rear = rrect(xb + 2.5, y - 6, (610.0 + HZ), (659.0 + HZ), 5, 72, 10)
    side = _fillet(box(xb, HIP_X + 30, 29.0, 35.0, (560.0 + HZ), (640.0 + HZ)), 2.0)
    web = box(xb, xb + 5, 29.0, 42.0, (610.0 + HZ), (650.0 + HZ))
    disc = cyl_between("y", (HIP_X, HIP_PITCH_Z), 34.0, 42.0, 40.0)
    hw("M4x10 socket head (roll bracket)", 12)
    return fuse(rear, side, web, disc)


def hip_cover() -> cq.Solid:
    """hip_roll link: smooth skin pad over the inboard face of the roll bracket, so the crotch reads as shell.
    2.5 mm, prints flat on its back face; two M3 into heat-set inserts in the bracket side plate."""
    x0, x1, z0, z1 = -48.0, 42.0, (556.0 + HZ), (652.0 + HZ)
    pad = (cq.Workplane("XY").placeSketch(
        cq.Sketch().rect(x1 - x0, z1 - z0).vertices().fillet(30.0),
        cq.Sketch().rect(x1 - x0 - 6, z1 - z0 - 6).vertices().fillet(27.0).moved(cq.Location(cq.Vector(0, 0, 2.5))))
        .loft().val())
    # local XY -> world XZ, extruding toward -y from the bracket face at y = 29
    pad = pad.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 90).translate(cq.Vector((x0 + x1) / 2, 28.9, (z0 + z1) / 2))
    hw("M3x8 socket head (hip cover)", 2)
    hw("M3 heat-set insert", 2)
    return pad


# ---------------------------------------------------------------- thigh / shin / foot

def _thigh_secs():
    return [
        (KNEE_Z + 12, HIP_X, 30.5, 31.0, 2.3),
        (KNEE_Z + 34, HIP_X, 32.5, 32.0, 2.3),
        (KNEE_Z + 80, HIP_X, 40.0, 32.0, 2.6),
        (KNEE_CAN_Z - 40, HIP_X + 1, 49.0, 37.0, 3.3),
        (KNEE_CAN_Z, HIP_X + 1, 52.5, 39.0, 3.5),
        (KNEE_CAN_Z + 34, HIP_X + 1, 50.0, 39.0, 3.2),
        (HIP_PITCH_Z - 34, HIP_X, 46.0, 38.0, 2.6),
        (HIP_PITCH_Z - 16, HIP_X, 40.0, 37.0, 2.3),
    ]


def thigh_shell() -> cq.Solid:
    y = HIP_Y
    secs = _thigh_secs()
    body = hollow(secs, y)
    body = cut(body, cyl_between("y", (HIP_X, HIP_PITCH_Z), y - 60, y + 60, D_HIP_HUB - 1))
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 60, y + 60, D_KNEE_HUB - 1))
    hw("M3x12 socket head (thigh shell)", 6)
    hw("M3 heat-set insert", 6)
    return body


def _yloft(stations, x, z):
    ws = [cq.Wire.makeCircle(r, cq.Vector(x, yy, z), cq.Vector(0, 1, 0)) for yy, r in stations]
    return cq.Solid.makeLoft(ws, True)


def _dome(y0, y1, yd, r0, r1, rend, n=10):
    """Ruled stations: straight band y0..y1 (r0->r1), then an elliptical dome y1..yd down to rend."""
    import math
    st = [(y0, r0), (y1, r1)]
    for k in range(1, n + 1):
        t = k / n
        yy = y1 + (yd - y1) * math.sin(t * math.pi / 2)
        st.append((yy, max(rend, r1 * math.cos(t * math.pi / 2))))
    return st


def hip_cap() -> cq.Solid:
    """Thigh link: smooth dome over the hip-pitch drive and hub, revolved about the pitch axis so it clears
    the pelvis at every pitch angle. Open inboard for the roll bracket. Prints dome-up, no supports; 2 M3 into the hub."""
    y = HIP_Y
    outer = _yloft(_dome(y - 30, y + 40, y + 54, 47.5, 48.0, 8.0), HIP_X, HIP_PITCH_Z)
    inner = _yloft(_dome(y - 31, y + 40, y + 51.5, 45.5, 45.5, 6.0), HIP_X, HIP_PITCH_Z)
    body = cut(outer, inner)
    body = cut(body, loft(_thigh_secs(), y, 2.3))  # sits on the thigh shell
    hw("M3x8 socket head (hip cap)", 2)
    hw("M3 heat-set insert", 2)
    return max(body.Solids(), key=lambda s: s.Volume())


def hip_hub() -> cq.Solid:
    """Thigh link: dark hub round the hip-pitch drive; inboard face open for the roll bracket boss."""
    y = HIP_Y
    s = tube_y(HIP_X, HIP_PITCH_Z, y - 39, y + 39, D_HIP_HUB, D_HIP_HUB - 2 * WALL)
    s = fuse(s, cyl_between("y", (HIP_X, HIP_PITCH_Z), y + 36, y + 39, D_HIP_HUB - 2))  # outer cap
    return s


def knee_hub() -> cq.Solid:
    y = HIP_Y
    s = tube_y(HIP_X, KNEE_Z, y - 33, y + 33, D_KNEE_HUB, D_KNEE_HUB - 2 * WALL)
    s = fuse(s, cyl_between("y", (HIP_X, KNEE_Z), y + 30, y + 33, D_KNEE_HUB - 2),
             cyl_between("y", (HIP_X, KNEE_Z), y - 33, y - 30, D_KNEE_HUB - 2))
    return s


def shank_shell() -> cq.Solid:
    y = HIP_Y
    xc = ANK_CAN_X
    secs = [
        (ANKLE_Z + 20, HIP_X, 24.0, 23.0, 2.3),
        (ANKLE_Z + 36, HIP_X - 1, 28.0, 25.0, 2.4),
        (ANK_CAN_Z[1] - 38, xc + 1, 42.0, 30.0, 3.0),
        (ANK_CAN_Z[1], xc, 52.5, 33.5, 3.5),
        ((ANK_CAN_Z[0] + ANK_CAN_Z[1]) / 2, xc, 50.0, 33.5, 3.3),
        (ANK_CAN_Z[0], xc, 52.5, 33.5, 3.5),
        (KNEE_Z - 34, xc + 2, 44.0, 32.5, 2.8),
        (KNEE_Z - 16, HIP_X, 36.0, 32.0, 2.4),
    ]
    body = hollow(secs, y)
    body = cut(body, cyl_between("y", (HIP_X, KNEE_Z), y - 60, y + 60, D_KNEE_HUB + 3))
    body = cut(body, ball(HIP_X, y, ANKLE_Z, D_ANKLE + 3))
    hw("M3x12 socket head (shin shell)", 6)
    hw("M3 heat-set insert", 6)
    return body


def ankle_hub() -> cq.Solid:
    """Ankle link: dark sphere over the 2-DOF cross joint."""
    s = cut(ball(HIP_X, HIP_Y, ANKLE_Z, D_ANKLE), ball(HIP_X, HIP_Y, ANKLE_Z, D_ANKLE - 2 * WALL))
    return s


def foot_shell() -> cq.Solid:
    """Slim egg-shaped foot that rises in a smooth dome into the ankle."""
    y = HIP_Y
    x0 = HIP_X - FOOT_BACK
    cxs = x0 + FOOT_L / 2
    a = FOOT_L / 2
    secs = [
        (PAD_H, cxs, a, FOOT_W / 2, None, 29.0),
        (PAD_H + FOOT_H - 4, cxs - 1, a - 2, FOOT_W / 2 - 2, None, 27.0),
        (PAD_H + FOOT_H + 6, cxs - 22, a - 30, 33.0, None, 26.0),
        (ANKLE_Z - 30, HIP_X + 8, 40.0, 29.0),
        (ANKLE_Z - 14, HIP_X + 2, 29.0, 27.0),
    ]
    body = loft(secs, y, n=2.2)
    body = cut(body, ball(HIP_X, y, ANKLE_Z, D_ANKLE + 3))
    # lighten: hollow the dome above the sole plate
    body = cut(body, loft([(PAD_H + 4, cxs - 1, a - 6, FOOT_W / 2 - 6, None, 24.0),
                           (PAD_H + FOOT_H + 4, cxs - 22, a - 34, 29.0, None, 22.0),
                           (ANKLE_Z - 30, HIP_X + 8, 36.0, 25.0),
                           (ANKLE_Z - 12, HIP_X + 2, 25.0, 23.0)], y, n=2.2))
    hw("M3x10 socket head (foot / ankle cross)", 4)
    hw("M3 heat-set insert", 4)
    return body


def rods_knee() -> cq.Solid:
    y = HIP_Y
    return cyl_between("z", (HIP_X + 18, y), KNEE_Z + 36, KNEE_CAN_Z, 8.0)  # front rod to the knee lever, inside the thigh


def rods_ankle() -> cq.Solid:
    y = HIP_Y
    return fuse(cyl_between("z", (HIP_X - 16, y - 12), ANKLE_Z + 24, ANK_CAN_Z[0], 6.0),
                cyl_between("z", (HIP_X - 16, y + 12), ANKLE_Z + 24, ANK_CAN_Z[1], 6.0))


# ---------------------------------------------------------------- assembly

def parts() -> list[Part]:
    out = []
    out.append(Part("waist_mate", waist_mate(), "base", "base", color="frame", note="Waist top lip, PETG-CF. Eight M4 up into the chest floor."))
    wfull = waist()
    for sy, s_ in ((1, "l"), (-1, "r")):
        half = sorted(wfull.intersect(box(-500, 500, 0, sy * 500, 0, 2000)).Solids(), key=lambda q: -q.Volume())[0]
        out.append(Part(f"waist_{s_}", half, "base", "base", color="frame", rot=(90 * sy, 0, 0),
                    note="Lofted waist half, prints seam-face down (3 walls / 15%). Three seam ribs, M3 + nyloc. Covers the hip-yaw drives; holds the power board, lidar, IMU, e-stop, switch and charge port. No battery here."))
    n_shell = "Single lofted shell, 2.4 mm PETG wall. Slides over the drive and closes with M3 into heat-set inserts. Prints upright with tree supports."
    for side in ("l", "r"):
        m = (lambda s: s) if side == "l" else _mirr
        out.append(Part(f"yaw_collar_{side}", m(yaw_sleeve(side)), "base", "base", color="skin", note="Collar round the hip-yaw drive."))
        out.append(Part(f"yaw_plate_{side}", m(yaw_plate()), f"{side}_hip_yaw", "base", color="skin", note="Hip-yaw output plate, PETG-CF."))
        out.append(Part(f"glute_{side}", m(glute()), f"{side}_hip_yaw", "base", color="skin", note="Rounded skin over the hip-roll drive. " + n_shell))
        out.append(Part(f"roll_bracket_{side}", m(roll_bracket()), f"{side}_hip_roll", "base", color="skin", note="Hip-roll output bracket to the hip-pitch drive, PETG-CF."))
        out.append(Part(f"hip_cover_{side}", m(hip_cover()), f"{side}_hip_roll", "base", color="skin", note="Crotch skin over the roll bracket, 2.5 mm PETG, two M3."))
        out.append(Part(f"hip_hub_{side}", m(hip_hub()), f"{side}_thigh", "base", color="skin", note="Hip hub round the hip-pitch drive."))
        out.append(Part(f"thigh_shell_{side}", m(thigh_shell()), f"{side}_thigh", "base", color="skin", note="Thigh: hip-pitch and knee drives inside. " + n_shell))
        out.append(Part(f"hip_cap_{side}", m(hip_cap()), f"{side}_thigh", "base", color="skin",
                        note="Smooth dome over the hip-pitch drive, turns with the thigh. Prints dome-up; 2 M3 into the hub."))
        out.append(Part(f"knee_hub_{side}", m(knee_hub()), f"{side}_thigh", "base", color="skin", note="Knee bearing hub (2 x 6808). Driven by the rod from the knee drive."))
        out.append(Part(f"shin_shell_{side}", m(shank_shell()), f"{side}_shank", "base", color="skin", note="Shin: both ankle drives in the calf. " + n_shell))
        out.append(Part(f"ankle_hub_{side}", m(ankle_hub()), f"{side}_ankle", "base", color="skin", note="Ankle cross-joint cover."))
        out.append(Part(f"foot_{side}", m(foot_shell()), f"{side}_foot", "base", color="skin", note="Egg-shaped foot with a dome into the ankle. Prints sole-down, 4 walls / 25%."))
        out.append(Part(f"seam_knee_{side}", m(_thin_ring_y(HIP_X, HIP_Y + 33, KNEE_Z, 40.0)), f"{side}_thigh", "base", color="skin", note="Thin dark joint ring on the knee hub."))
    return out


def bought() -> list[Bought]:
    import vendor as V

    out = []
    top, bot = PELVIS_TOP, PELVIS_BOT
    # One 10S2P 21700 pack (20 x 5 Ah cells, 36 V, 360 Wh) inside the chest cavity.
    # Torso frame (lift link, lift = 0): centre column of the chest, between the side boards.
    pack = rrect(-12.0, 0.0, 256.0, 336.0, 112.0, 92.0, 10.0)
    out.append(Bought("battery_pack", pack, "lift", "torso", "battery", 1550.0, "pack21700", "dark"))
    bms = V.place(V.small_board(70, 40, (12, 12, 2), look="pcb_black"), (-12.0, 0.0, 337.0), xdir=(1, 0, 0), zdir=(0, 0, 1))
    out += V.boughts("bms", bms, "lift", "torso", "electronics", 40, "bms10s")
    # waist electronics (base link, standing frame)
    lid = V.place(V.rplidar_c1(), (26.0, 0, bot + 3), xdir=(1, 0, 0), zdir=(0, 0, 1))
    out += V.boughts("lidar", lid, "base", "base", "electronics", 150, "rplidar")
    pb = V.place(V.small_board(62, 50, (14, 14, 3), look="pcb_black"), (-38.0, 0, bot + 6), xdir=(1, 0, 0), zdir=(0, 0, 1))
    out += V.boughts("power_board", pb, "base", "base", "electronics", 60, "powerboard")
    imu = V.place(V.small_board(25.6, 22.7), (-38.0, 0, bot + 24), xdir=(1, 0, 0), zdir=(0, 0, 1))
    out += V.boughts("imu", imu, "base", "base", "electronics", 8, "bno085")
    es = V.place(V.estop(), (-47.0, 0, top - 30), xdir=(0, 1, 0), zdir=(-1, 0, 0))
    out += V.boughts("estop", es, "base", "base", "electronics", 40, "estop")
    rocker = fuse(box(-56, -36, 80, 103, bot + 8, bot + 24), box(-54, -38, 103, 104.5, bot + 10, bot + 22))
    out.append(Bought("main_switch", rocker, "base", "base", "electronics", 25, "rocker", "black"))
    ch = V.place(V.gx16(), (-46.0, -103.5, bot + 14), xdir=(1, 0, 0), zdir=(0, -1, 0))
    out += V.boughts("charge", ch, "base", "base", "electronics", 20, "gx16")
    for side, sy in (("l", 1), ("r", -1)):
        y = sy * HIP_Y
        x0 = HIP_X - FOOT_BACK
        heel = rrect(x0 + 32, y, 0, PAD_H, 52, 50, 16)
        toe = rrect(x0 + 124, y, 0, PAD_H, 72, 64, 22)
        out.append(Bought(f"foot_pad_heel_{side}", heel, f"{side}_foot", "base", "wheel", 25, "footpad", "rubber"))
        out.append(Bought(f"foot_pad_toe_{side}", toe, f"{side}_foot", "base", "wheel", 35, "footpad", "rubber"))
        m = (lambda s: s) if sy > 0 else _mirr
        out.append(Bought(f"knee_rod_{side}", m(rods_knee()), f"{side}_thigh", "base", "metal", 30, "rod", "steel"))
        out.append(Bought(f"ankle_rods_{side}", m(rods_ankle()), f"{side}_shank", "base", "metal", 40, "rod", "steel"))
    return out


def joints() -> list[Joint]:
    L = LIMITS
    out = []
    for side, sy in (("l", 1), ("r", -1)):
        y = sy * HIP_Y
        raw = [
            ("hip_yaw", "base", "hip_yaw", (HIP_X, y, YAW_Z), (0, 0, 1), "a1b_M"),
            ("hip_roll", "hip_yaw", "hip_roll", (HIP_X, y, ROLL_Z), (1, 0, 0), "a1b_M"),
            ("hip_pitch", "hip_roll", "thigh", (HIP_X, y, HIP_PITCH_Z), (0, 1, 0), "a1b_L"),
            ("knee", "thigh", "shank", (HIP_X, y, KNEE_Z), (0, 1, 0), "a1b_L"),
            ("ankle_pitch", "shank", "ankle", (HIP_X, y, ANKLE_Z), (0, 1, 0), "a1b_M"),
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
    """Drive placements: (output face, axis out of the face, x ref, size, housing link, boss link).
    The knee and ankle drives sit up the limb (housing and boss on the same link) and drive
    through rods; the hip drives sit at the joint."""
    y = HIP_Y
    return {
        "hip_yaw": ((HIP_X, y, YAW_Z), (0, 0, -1), (1, 0, 0), "M", "base", "hip_yaw"),
        "hip_roll": ((ROLL_CAN_X0, y, ROLL_Z), (1, 0, 0), (0, 0, -1), "M", "hip_yaw", "hip_roll"),
        "hip_pitch": ((HIP_X, y - 30, HIP_PITCH_Z), (0, -1, 0), (0, 0, -1), "L", "thigh", "hip_roll"),
        "knee": ((HIP_X, y + 34.25, KNEE_CAN_Z), (0, 1, 0), (0, 0, 1), "L", "thigh", "thigh"),  # L: walking RMS overheats an M
        "ankle_pitch": ((ANK_CAN_X, y + 21.25, ANK_CAN_Z[0]), (0, 1, 0), (0, 0, 1), "M", "shank", "shank"),
        "ankle_roll": ((ANK_CAN_X, y + 21.25, ANK_CAN_Z[1]), (0, 1, 0), (0, 0, 1), "M", "shank", "shank"),
    }

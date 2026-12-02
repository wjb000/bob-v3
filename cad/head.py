"""Head: pan/tilt neck on two STS3215, white shell, dark visor with two round
GC9A01 'eyes' and a 38 mm USB wide-angle camera behind a round lens window.
"""

from __future__ import annotations

import math

import cadquery as cq

import params as P
from lib import Bought, Joint, Part, box, cbox, cut, cyl, cyl_between, fuse, hw, rrect, rrect_shell, se_loft, tube_between
from arm import _horn_holes

S = P.SHOULDER_Z0
NX = P.NECK_X  # pan axis x
PAN_HORN_Z = S + 51.0  # top of the pan horn (servo face at S+47, torso top at S+50)
HEAD_DROP = 20.0  # Rev E: head sits 20 mm lower than v3.0, the helmet skirt nearly meets the chest top
SH = S - HEAD_DROP
TILT_Z = SH + P.TILT_Z
HX0, HX1 = P.HEAD_CX - P.HEAD_D / 2 + 4, P.HEAD_CX + P.HEAD_D / 2 + 4
HCX = (HX0 + HX1) / 2
HZ0, HZ1 = SH + 104.0, SH + 104.0 + P.HEAD_H
HR = 34.0  # big corner radius: the floor plate follows the rounded head
HWALL = 2.5
# The shell is one open-bottom print that drops over the frame, eye plate and camera from
# above, so its bottom edge is straight inside (no 8 mm chamfer that would narrow the
# opening below the eye plate). The frame plate is the head's floor: it sits 8 mm up
# inside the shell skirt, and 4 screws go up through it into the shell.
HCHAMF_TOP, HCHAMF_BOT = 20.0, 1.5
SHELL_Z0 = HZ0 + 1.0 - 18.0  # Rev E: skirt 18 mm lower, hides the neck (head ~142 mm chin to crown, 12%)  # skirt 1 mm shorter than the old floor, so the square bottom edge keeps the old chin clearance
FRAME_Z = (SH + 112.0, SH + 116.0)
FLOOR = dict(lx=140.0, ly=140.0, r=30.0)  # Rev F: oversize, the plate is clipped to the egg section (head_frame intersects the loft)
FLOOR_BOSS_H = 12.0  # shell corbel height above the frame plate
VISOR = dict(w=128.0, h=80.0, zc=SH + 176.0, r=24.0)
EYE_Z = SH + 146.0
EYE_Y = 21.0
EYE_ARM_Y = 13.0  # eye plate arms, inboard of the eye pin holes
CAM_Z = SH + 184.0
# tilt servo: shaft along +Y at (NX, TILT_Z), body forward of the shaft
TILT_BODY = dict(x=(NX - P.STS_SHAFT_FROM_END, NX - P.STS_SHAFT_FROM_END + P.STS_L), y=(-22.0, 13.0),
                 z=(TILT_Z - P.STS_W / 2, TILT_Z + P.STS_W / 2))
TILT_HORN_Y = 13.0 + 4.0
POST_X = (HX1 - 38.0, HX1 - 30.0)
EAR_X, EAR_Z, EAR_D, EAR_T, EAR_SPIGOT = HCX, SH + 176.0, 50.0, 6.0, 20.0
# The collar is printed on the yoke (ribs to the column), so it sits flat on the bed with the disc.
# Its back is 13 mm deeper than the old clip-on collar to give the neck harness a channel behind the column.
COLLAR = dict(cx=NX + 3.0, cy=-4.0, lx=72.0, ly=46.0, r=20.0, z0=PAN_HORN_Z, z1=S + 66.0, wall=2.0)  # slim neck
HARNESS_X = NX - 24.0  # neck harness centreline behind the column (x), from the neck_mount hole up into the head
# Head camera: 38 x 38 board on 4 short bosses in front of the post, lens through a round
# 45 degree window in the visor (prints face down without support, clears the 120 degree lens).
CAM_BOARD_X = HX1 - HWALL - 2 - 20.5 - 0.3  # board front face (vendor.rgb_cam origin)
CAM_HOLE = P.HEAD_CAM_HOLE


def neck_cover() -> cq.Shape:
    """Rev E: slim light neck sleeve round the yoke and tilt servo, turns with the pan. 3 mm clear of both,
    3 mm above the chest top, tucks under the helmet skirt. Prints standing, no supports; 2 M3 into the yoke."""
    z0, z1 = SH + 61.0, SH + 94.0
    cx = NX + 2.5
    outer = rrect(cx, 0, z0, z1, 84.0, 73.0, 14.0)
    inner = rrect(cx, 0, z0 - 1, z1 + 1, 79.0, 68.0, 11.5)
    hw("M3x8 socket head (neck sleeve)", 2)
    return cut(outer, inner)


def neck_yoke() -> cq.Shape:
    z0 = PAN_HORN_Z
    disc = cyl((NX, 0, z0), "z", 34, 5)
    tb = TILT_BODY
    cradle = box(tb["x"][0] - 3, tb["x"][1] + 3, tb["y"][0] - 3, tb["y"][1] + 0.01, tb["z"][0] - 3, tb["z"][1] + 3)
    column = box(NX - 12, NX + 12, -16, 8, z0, tb["z"][0])
    c = COLLAR
    collar = rrect_shell(c["cx"], c["cy"], c["z0"], c["z1"], c["lx"], c["ly"], c["r"], c["wall"], open_top=True, open_bot=True)
    # three ribs tie the collar to the column; the back (-x) quadrant stays open for the neck cables
    ri = 0.5  # into the collar wall
    ribs = [box(NX + 12 - 0.01, c["cx"] + c["lx"] / 2 - c["wall"] + ri, -1.5, 1.5, z0, c["z1"] - 4),
            box(NX - 1.5, NX + 1.5, 8 - 0.01, c["cy"] + c["ly"] / 2 - c["wall"] + ri, z0, c["z1"] - 4),
            box(NX - 1.5, NX + 1.5, c["cy"] - c["ly"] / 2 + c["wall"] - ri, -16 + 0.01, z0, c["z1"] - 4)]
    stub = box(NX - 18.0, NX - 12 + 0.01, -2.0, 2.0, z0 + 18, z0 + 28)
    s = fuse(disc, column, cradle, collar, stub, *ribs)
    tools = [box(tb["x"][0] - 0.3, tb["x"][1] + 0.3, tb["y"][0] - 0.3, tb["y"][1] + 5, tb["z"][0] - 0.3, tb["z"][1] + 0.3)]
    tools += _horn_holes((NX, 0, 0), "z", z0, (0, 0, 1), depth=8)
    # tie stub on the column's back face: the tilt servo lead and the three USB leads run up the
    # open back of the collar behind it and are zip-tied through its slot before they enter the head
    tools.append(box(NX - 16.0, NX - 13.5, -2.0 - 0.5, 2.0 + 0.5, z0 + 21, z0 + 25))
    # idler pin boss on the -Y side of the cradle
    tools.append(cyl_between("y", (NX, TILT_Z), tb["y"][0] - 4, tb["y"][0] + 1, P.M3_INSERT))
    hw("M3 heat-set insert", 1)
    return cut(s, *tools)


def head_frame() -> cq.Shape:
    tb = TILT_BODY
    plate = rrect(HCX, 0, FRAME_Z[0], FRAME_Z[1], FLOOR["lx"], FLOOR["ly"], FLOOR["r"])
    cheek_h = box(NX - 14, NX + 14, TILT_HORN_Y, TILT_HORN_Y + 5, TILT_Z - 14, FRAME_Z[1])
    cheek_i = box(NX - 14, NX + 14, tb["y"][0] - 3 - 6, tb["y"][0] - 3 - 1, TILT_Z - 14, FRAME_Z[1])
    rounds = [cyl_between("y", (NX, TILT_Z), TILT_HORN_Y, TILT_HORN_Y + 5, 28),
              cyl_between("y", (NX, TILT_Z), tb["y"][0] - 9, tb["y"][0] - 4, 28)]
    # camera post; the eye plate hangs off its front
    post = box(POST_X[0], POST_X[1], -40, 40, FRAME_Z[1] - 0.01, CAM_Z + CAM_HOLE / 2 + 5)
    bx0, bx1 = POST_X[1] - 0.01, CAM_BOARD_X - 1.6 - 0.2  # bosses stop 0.2 mm short of the board back
    cam_pts = [(y, CAM_Z + z) for y in (-CAM_HOLE / 2, CAM_HOLE / 2) for z in (-CAM_HOLE / 2, CAM_HOLE / 2)]
    bosses = [cyl_between("x", p, bx0, bx1, 5.0) for p in cam_pts]
    s = fuse(plate, cheek_h, cheek_i, *rounds, post, *bosses).intersect(_head_loft(HWALL + 0.4, extend=60.0))  # Rev E: frame follows the round helmet
    tools = _horn_holes((NX, 0, TILT_Z), "y", TILT_HORN_Y, (0, 1, 0), depth=8)
    tools.append(cyl_between("y", (NX, TILT_Z), tb["y"][0] - 10, tb["y"][0] - 3, P.M3))
    for p in cam_pts:  # M2 thread-forming from the front, through the board into the boss
        tools.append(cyl_between("x", p, POST_X[1] - 6, bx1 + 1, 1.7))
    # windows through the post: camera USB lead behind the board, eye SPI lead between the eye-plate arms
    tools.append(box(POST_X[0] - 1, POST_X[1] + 1, -9, 9, CAM_Z - 6, CAM_Z + 6))
    tools.append(box(POST_X[0] - 1, POST_X[1] + 1, -5, 5, EYE_Z - 6, EYE_Z + 6))
    for y in (-EYE_ARM_Y, EYE_ARM_Y):  # eye plate screws
        tools.append(cyl_between("x", (y, EYE_Z), POST_X[0] - 1, POST_X[1] + 1, P.M3))
        tools.append(cyl_between("x", (y, EYE_Z), POST_X[0] - 1, POST_X[0] + 3, P.M3_HEAD))
    # clear the tilt cradle
    tools.append(rrect(NX + 18, -5, FRAME_Z[0] - 1, FRAME_Z[1] + 1, 92, 41, 8))
    for x, y in _floor_pts():  # the shell's corbels sit on the plate here
        tools.append(cyl((x, y, FRAME_Z[0] - 1), "z", P.M3, FRAME_Z[1] - FRAME_Z[0] + 2))
    hw("M2x8 thread-forming (head camera)", len(cam_pts))
    return cut(s, *tools)


def _floor_pts():
    """Screw points: up through the frame plate into an insert in a corbel on each side wall."""
    pts = []
    for x in (HCX - 57, HCX - 40):
        yi = _wall_y(x, FRAME_Z[1] + 6) - HWALL - 7.0
        pts += [(x, -yi), (x, yi)]
    return pts


def _corbel(x, sy) -> cq.Shape:
    """Boss on the inside of a side wall, standing on the frame plate. 45 degree top so the
    shell prints top-down without support under it."""
    yw = sy * (_wall_y(x, FRAME_Z[1] + 6) - HWALL + 1.0)  # 1 mm into the wall
    u = 13.0  # reach in from the wall
    z0, z1 = FRAME_Z[1], FRAME_Z[1] + FLOOR_BOSS_H
    pts = [(0.0, z0), (u, z0), (u, z1), (0.0, z1 + u)]
    prof = cq.Workplane("YZ").workplane(offset=x - 5.0).polyline([(yw - sy * a, z) for a, z in pts]).close().extrude(10.0)
    return prof.val()


# Faceless rounded head: superellipse sections (z, a = half depth, b = half width, n), round crown.
# The crown roll-off stays at or under 45 degrees so the shell prints crown-down with no support.
# Rev E: smaller helmet, 140 wide x 114 deep x 121 tall (was 176 x 120 x 141), rounder sections.
HEAD_SECS = [(SHELL_Z0, 55.0, 50.0, 2.2), (SH + 112.0, 62.0, 64.0, 2.4), (SH + 150.0, 64.0, 66.0, 2.4),
             (SH + 190.0, 62.0, 64.0, 2.3), (SH + 213.0, 55.0, 57.0, 2.2), (SH + 225.0, 45.0, 46.0, 2.1),
             (SH + 234.0, 32.0, 32.0, 2.0)]  # Rev F egg: taller than wide (147 x 132), round crown, narrow chin
HEAD_DX = -8.0  # Rev E: helmet grows 16 mm at the back only (egg plan, 130 deep); face stays put
# Face window: the visor wraps the whole front (rounded rectangle seen from the front).
# Rev F: the dark visor wraps the whole front and curves round the sides, no frame: the shell stays only behind
# the plane x0 and above the crown line z1 (it opens to the bottom edge, so the shell still prints crown-down).
FACE = dict(w=240.0, z0=SHELL_Z0 - 14.0, z1=SH + 270.0, r=20.0, x0=HCX - 26.0)


def _head_loft(inset=0.0, extend=0.0):
    secs = []
    for k, (z, a, b, n) in enumerate(HEAD_SECS):
        if k == 0:
            z -= extend
        elif k == len(HEAD_SECS) - 1:
            z -= inset
        secs.append((z, HCX + HEAD_DX, a - inset, b - inset, n))
    return se_loft(secs)


def _face_prism(grow=0.0):
    f = FACE
    h = f["z1"] - f["z0"] + 2 * grow
    return (cq.Workplane("YZ").workplane(offset=f["x0"] - grow).center(0, (f["z0"] + f["z1"]) / 2).sketch()
            .rect(f["w"] + 2 * grow, h).vertices().fillet(f["r"] + grow).finalize().extrude(120).val())


def _wall_y(x, z):
    """Half width of the outer shell wall at (x, z) from the loft sections."""
    sec = HEAD_SECS
    for (z0, a0, b0, n0), (z1, a1, b1, n1) in zip(sec, sec[1:]):
        if z0 <= z <= z1:
            t = (z - z0) / (z1 - z0)
            a, b, n = a0 + t * (a1 - a0), b0 + t * (b1 - b0), n0 + t * (n1 - n0)
            return b * max(0.0, 1.0 - (abs(x - (HCX + HEAD_DX)) / a) ** n) ** (1.0 / n)
    return 0.0


def head_shell() -> cq.Shape:
    """One print, crown-down, open at the bottom. The skirt hides the frame plate, which is the floor."""
    outer = _head_loft()
    s = cut(outer, _head_loft(HWALL, extend=2.0))
    adds, tools = [], []
    for x, y in _floor_pts():
        adds.append(_corbel(x, 1 if y > 0 else -1))
        tools.append(cyl((x, y, FRAME_Z[1] - 0.01), "z", P.M3_INSERT, P.M3_INSERT_DEPTH))
    s = fuse(s, *adds).intersect(outer)
    tools.append(_face_prism(0.3))  # visor opening
    hw("M3x10 socket head", len(_floor_pts()))
    hw("M3 heat-set insert", len(_floor_pts()))
    return cut(s, *tools)


def visor() -> cq.Shape:
    """Wrap-around face plate, translucent smoke PETG, 2.5 mm, flush with the shell. The eye TFTs glow through it
    when on (faceless when off); the head camera looks out through a 13 mm window, black on black.
    A 6 mm lip behind the shell wall holds it; 4 dabs of CA bond the lip. Prints lip-down, face up, no supports."""
    face = cut(_head_loft().intersect(_face_prism()), _head_loft(HWALL))
    band = cut(_head_loft(HWALL), _head_loft(HWALL + 1.6))
    lip = band.intersect(cut(_face_prism(6.0), _face_prism(-3.0)))
    s = fuse(face, lip)
    r0, xb = 6.5, HX1 - HWALL - 4.0
    h = 14.0
    return cut(s, cq.Solid.makeCone(r0, r0 + h, h, cq.Vector(xb, 0, CAM_Z), cq.Vector(1, 0, 0)))


EYE_PLATE_X = (HX1 - HWALL - 12.5 - 4, HX1 - HWALL - 12.5)  # 3.5 mm further back: the rounder face curves in at the eyes


def eye_plate() -> cq.Shape:
    x0, x1 = EYE_PLATE_X
    plate = cq.Workplane("YZ").workplane(offset=x0).center(0, EYE_Z).sketch().rect(82, 44).vertices().fillet(10) \
        .finalize().extrude(x1 - x0).val()
    arms = [box(POST_X[1], x0 + 0.5, y - 7, y + 7, EYE_Z - 7, EYE_Z + 7) for y in (-EYE_ARM_Y, EYE_ARM_Y)]
    s = fuse(plate, *arms)
    tools = []
    for y in (-EYE_Y, EYE_Y):
        tools.append(cyl_between("x", (y, EYE_Z), x1 - 2.2, x1 + 1, P.EYE_PCB + 0.6))  # module recess
        tools.append(cyl_between("x", (y, EYE_Z), x0 - 1, x1, 22))  # flex / pins
    for y in (-EYE_ARM_Y, EYE_ARM_Y):
        tools.append(cyl_between("x", (y, EYE_Z), POST_X[1] - 1, POST_X[1] + 10, 2.6))
    hw("M3x12 thread-forming (eye plate)", 2)
    return cut(s, *tools)


def ear(sy) -> cq.Shape:
    """Dark ear pod: speaker and mic grille, press-fits into the side wall."""
    y0 = sy * (P.HEAD_W / 2)
    disc = cyl_between("y", (EAR_X, EAR_Z), y0, y0 + sy * EAR_T, EAR_D)
    rim = cyl_between("y", (EAR_X, EAR_Z), y0 + sy * (EAR_T - 1.5), y0 + sy * EAR_T, EAR_D - 3)
    spigot = tube_between("y", (EAR_X, EAR_Z), y0 - sy * 6, y0 + sy * 0.5, EAR_SPIGOT, EAR_SPIGOT - 4)
    s = fuse(disc.cut(rim), spigot)
    tools = []
    for r, n in ((0, 1), (6, 6), (12, 12), (18, 18)):
        for i in range(n):
            a = 2 * math.pi * i / n
            tools.append(cyl_between("y", (EAR_X + r * math.cos(a), EAR_Z + r * math.sin(a)), y0 - sy * 7, y0 + sy * 8, 2.4))
    return cut(s, *tools)


def parts() -> list[Part]:
    out = [
        Part("neck_yoke", neck_yoke(), "head_pan", "head", color="skin",
             note="Pan horn below, tilt servo cradle above, and the neck collar printed on (hides the pan horn). "
                  "Prints on the disc and collar rim; support under the cradle."),
        Part("head_frame", head_frame().intersect(_head_loft(HWALL + 0.3, extend=2.0)), "head_tilt", "head", color="dark", rot=(0, -90, 0),
             note="Tilt horn and idler, camera post, eye plate. Its plate is the head's floor, dark so the underside "
                  "matches the visor, ears and neck. "
                  "Prints standing on the plate's back edge; use a brim."),
        Part("eye_plate", eye_plate(), "head_tilt", "head", color="frame", note="Two GC9A01 round TFTs."),
        Part("visor", visor(), "head_tilt", "head", color="visor", rot=(0, -90, 0), material="PETG",
             note="Translucent smoke PETG, 2.5 mm. Prints lip-down, face up. Eyes glow through; 13 mm camera window."),
    ]
    out.append(Part("head_shell", head_shell(), "head_tilt", "head", color="shell", rot=(180, 0, 0), walls=3, infill=15,
                    note="One piece, crown down (45 degree crown roll-off, no supports), open at the bottom, 2.5 mm walls. "
                         "Visor drops in from inside. Drops over the frame; "
                         "4 M3x10 up through the frame plate into the side-wall inserts."))
    return out


def bought() -> list[Bought]:
    import vendor as V

    out = []
    out += V.boughts("tilt_servo", V.place(V.sts3215(), (NX, TILT_BODY["y"][1], TILT_Z), xdir=(1, 0, 0), zdir=(0, 1, 0)),
                     "head_pan", "head", "actuator", P.STS_MASS, "sts3215")
    out += V.boughts("head_cam", V.place(V.rgb_cam(), (HX1 - HWALL - 2 - 20.5 - 0.3, 0, CAM_Z)), "head_tilt", "head", "electronics", 25, "headcam")
    out += V.boughts("esp32s3_head", V.place(V.small_board(25, 52, (10, 10, 1.5)), (HCX - 30, 0, SH + 135)), "head_tilt", "head",
                     "electronics", 10, "esp32s3")
    out += V.boughts("mic_array", V.place(V.mic_array(), (HCX - 10, 0, SH + 208.0)), "head_tilt", "head", "electronics", 20, "mic")
    for y in (-EYE_Y, EYE_Y):
        pcs = V.place(V.round_tft(), (EYE_PLATE_X[1] - 2.2, y, EYE_Z), xdir=(0, 1, 0), zdir=(1, 0, 0))
        out += V.boughts(f"eye_{'l' if y > 0 else 'r'}", pcs, "head_tilt", "head", "electronics", 8, "eye")
    return out


def joints() -> list[Joint]:
    L = P.LIMITS
    return [
        Joint("head_pan", "hinge", "lift", "head_pan", (NX, 0, PAN_HORN_Z), (0, 0, 1), L["head_pan"], "sts3215"),
        Joint("head_tilt", "hinge", "head_pan", "head_tilt", (NX, 0, TILT_Z), (0, 1, 0), L["head_tilt"], "sts3215"),
    ]

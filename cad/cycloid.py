"""CY: Bob's leg, waist and arm actuator. A printed cycloidal drive after the Berkeley Humanoid Lite.

Berkeley Humanoid Lite (Chi, Liao, Long, Huang, Shao, Nikolic, Li, Sreenath, RSS 2025, arXiv 2504.17249;
github.com/HybridRobotics/Berkeley-Humanoid-Lite, code MIT, hardware CC BY-SA 4.0) drives every joint with
an off-the-shelf drone outrunner through a 3D-printed cycloidal reducer, an AS5600 magnetic encoder and an
ST B-G431B-ESC1 board running the Recoil firmware on CAN. It ships two sizes, built round a MAD M6C12 150KV
("6512") and a 5010 motor; the 6512 size is set by its 6811 output bearing. This module follows that
architecture. It is not BHL's CAD (that lives in Onshape): it is a parametric model at the same layout,
and BHL does not publish pin counts, eccentricity or torque, so those numbers are ours. Bob is 1.3 m and
about 1.2x BHL's mass, so hip roll, hip pitch and knee use a third, larger size on an 8108 motor.

    c50  5010 outrunner          6808 output bearing   15:1   hip yaw, arm yaw, elbow, ankle roll
    c65  MAD M6C12 150KV (6512)  6811 output bearing   15:1   ankle pitch, waist, shoulders
    c80  8108 outrunner          6814 output bearing   15:1   hip roll, hip pitch, knee

Local frame: +z is the output. The output face is z = 0 and the output flange (it turns) is z 0..FL.
The body is z < 0 and the rear face is z = -LEN.

    flange  carrier, 8 x M3 inserts on out_pcd: the child link bolts here
    lip     housing front lip, holds the output bearing's outer race
    bearing output bearing on the carrier hub
    spacer  printed, clamps the bearing's inner race behind the carrier
    discs   two cycloid discs, 180 deg apart, on two eccentric bearings
    pins    N steel dowels in the housing (the ring), output screws through the disc holes
    back    carrier back ring, the output screws' nuts
    ledge   housing step that holds the ring pins from behind
    motor   outrunner, rotor forward: the eccentric hub screws to the rotor bell
    cap     rear cap: stator screws, magnet pocket, AS5600, ESC. The parent link bolts through it.

Ratio: N pins and N-1 lobes, output = -input / (N-1). N = 16 is BHL's 15:1 (motor_configuration.json).
"""

from __future__ import annotations

import math

import numpy as np

# Every value marked VERIFY is a datasheet or listing figure. Each touches one printed part (the rear cap
# for the motor, the housing for a bearing). See VERIFY.md.
SIZES = {
    "c50": dict(
        motor="5010 outrunner, 24 V", motor_d=57.0, motor_h=25.0, motor_mass=95.0,  # VERIFY
        stator_pcd=25.0, stator_n=4, rotor_pcd=16.0, rotor_n=4,  # VERIFY on the motor in hand
        N=16, R=22.0, pin_d=3.0, e=0.8, td=5.0,
        out_brg=(40.0, 52.0, 7.0, "6808", 32.0), ecc_brg=(10.0, 19.0, 5.0, "6800", 6.0), front_brg=(5.0, 11.0, 5.0, "685", 2.0),
        op_n=6, op_d=3.0, op_r=14.5, nut_af=5.9, nut_t=2.6,
        D=74.0, FL=3.5, out_d=48.0, out_pcd=33.0, out_n=6, cap_n=6, cap_h=17.0, back_t=3.5,
        # torque at the flange, N·m, and no-load speed, rad/s. Estimates from motor Kt and current: VERIFY.
        tau_peak=9.0, tau_rated=3.5, vel=20.0, armature=0.012,
    ),
    "c65": dict(
        motor="MAD M6C12 150KV (6512)", motor_d=72.0, motor_h=26.0, motor_mass=195.0,  # VERIFY
        stator_pcd=30.0, stator_n=4, rotor_pcd=20.0, rotor_n=4,  # VERIFY
        N=16, R=30.0, pin_d=4.0, e=1.1, td=5.0,
        out_brg=(55.0, 72.0, 9.0, "6811", 85.0), ecc_brg=(17.0, 26.0, 5.0, "6803", 8.0), front_brg=(8.0, 16.0, 5.0, "688", 4.0),
        op_n=8, op_d=4.0, op_r=19.5, nut_af=7.0, nut_t=3.2,
        D=90.0, FL=4.0, out_d=66.0, out_pcd=46.0, out_n=8, cap_n=6, cap_h=17.0, back_t=4.0,
        tau_peak=21.0, tau_rated=7.5, vel=25.0, armature=0.03,
    ),
    "c80": dict(
        motor="8108 outrunner, ~100 KV, 24 V", motor_d=89.0, motor_h=27.0, motor_mass=300.0,  # VERIFY
        stator_pcd=40.0, stator_n=4, rotor_pcd=25.0, rotor_n=4,  # VERIFY
        N=16, R=38.0, pin_d=5.0, e=1.4, td=7.0,
        out_brg=(70.0, 90.0, 10.0, "6814", 160.0), ecc_brg=(25.0, 37.0, 7.0, "6805", 23.0), front_brg=(10.0, 19.0, 5.0, "6800", 6.0),
        op_n=8, op_d=5.0, op_r=25.5, nut_af=8.0, nut_t=4.0,
        D=106.0, FL=5.0, out_d=82.0, out_pcd=60.0, out_n=10, cap_n=8, cap_h=17.0, back_t=5.0,
        tau_peak=38.0, tau_rated=15.0, vel=16.0, armature=0.06,
    ),
}
RATIO = SIZES["c65"]["N"] - 1  # 15 for every size
EFF = 0.90  # BHL measured about 90% over most of the range (paper Sec. IV-A)
ESC = (40.0, 32.0, 8.0)  # B-G431B-ESC1 power board envelope, VERIFY
AS5600 = (23.0, 23.0, 1.6)


def Z(k: str) -> dict:
    """Axial stack for one size: every z boundary, front (0) to rear (-LEN)."""
    s = SIZES[k]
    bi, bo, bw = s["out_brg"][:3]
    z = {}
    z["flange"] = (0.0, s["FL"])
    z["front"] = -0.5  # housing front face
    z["brg"] = (-2.5 - bw, -2.5)
    z["lip"] = (-2.5, -0.5)
    z["spacer"] = (z["brg"][0] - 1.5, z["brg"][0])
    d1 = (z["spacer"][0] - 0.3 - s["td"], z["spacer"][0] - 0.3)
    d2 = (d1[0] - 0.4 - s["td"], d1[0] - 0.4)
    z["disc1"], z["disc2"] = d1, d2
    z["back"] = (d2[0] - 0.3 - s["back_t"], d2[0] - 0.3)
    z["ledge"] = (z["back"][0] - 3.5, z["back"][0] - 0.5)
    z["pins"] = (z["ledge"][1], d1[1])
    z["motor"] = (z["ledge"][0] - 1.5 - s["motor_h"], z["ledge"][0] - 1.5)
    z["cap"] = (z["motor"][0] - s["cap_h"], z["motor"][0])
    z["len"] = -z["cap"][0]
    return z


def length(k: str) -> float:
    """Rear face to the output face."""
    return Z(k)["len"]


def radius(k: str) -> float:
    return SIZES[k]["D"] / 2.0


# params.py reads the sizes above, so the project imports come after them.
import cadquery as cq  # noqa: E402

import params as P  # noqa: E402
import lib  # noqa: E402  (module import: lib imports params, which imports this file)


# ---------------------------------------------------------------- the cycloid disc

def _profile(k: str, n_per_lobe: int = 14):
    """Disc outline in its own frame: centre at the origin, touches all N pins when offset +e along x.

    x = R cos t - r cos(t + psi) - e cos(N t)
    y = -R sin t + r sin(t + psi) + e sin(N t)
    psi = atan2(sin((1-N) t), R/(e N) - cos((1-N) t))
    Checked numerically: every pin is at exactly r from the outline (cad/cycloid.py check()).
    """
    s = SIZES[k]
    R, r, e, N = s["R"], s["pin_d"] / 2, s["e"], s["N"]
    n = (N - 1) * n_per_lobe
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    psi = np.arctan2(np.sin((1 - N) * t), R / (e * N) - np.cos((1 - N) * t))
    x = R * np.cos(t) - r * np.cos(t + psi) - e * np.cos(N * t)
    y = -R * np.sin(t) + r * np.sin(t + psi) + e * np.sin(N * t)
    return np.c_[x, y]


def _ring_xy(n, r, start=0.0):
    return [(r * math.cos(start + 2 * math.pi * i / n), r * math.sin(start + 2 * math.pi * i / n)) for i in range(n)]


def disc(k: str, which: int = 1) -> cq.Shape:
    """Disc 1 sits on the +e cam; disc 2 is disc 1 turned 180 degrees about the axis (15 lobes, even pin count)."""
    s = SIZES[k]
    z0, z1 = Z(k)["disc1"]
    pts = [(float(x) + s["e"], float(y)) for x, y in _profile(k)]
    body = cq.Workplane("XY").workplane(offset=z0).spline(pts, periodic=True).close().extrude(z1 - z0).val()
    tools = [lib.cyl((s["e"], 0, z0 - 1), "z", s["ecc_brg"][1] + 0.1, z1 - z0 + 2)]  # eccentric bearing seat
    for x, y in _ring_xy(s["op_n"], s["op_r"]):
        tools.append(lib.cyl((x + s["e"], y, z0 - 1), "z", s["op_d"] + 2 * s["e"] + 0.15, z1 - z0 + 2))
    d = lib.cut(body, *tools)
    if which == 2:
        d = d.rotate((0, 0, 0), (0, 0, 1), 180).translate((0, 0, Z(k)["disc2"][0] - z0))
    return d


# ---------------------------------------------------------------- printed parts

def housing(k: str) -> cq.Shape:
    s, z = SIZES[k], Z(k)
    bi, bo, bw = s["out_brg"][:3]
    R, pd = s["R"], s["pin_d"]
    body = lib.cyl((0, 0, z["cap"][1]), "z", s["D"], z["front"] - z["cap"][1])
    tools = [
        lib.cyl((0, 0, z["lip"][0] - 0.01), "z", bo - 5.0, 3.0),  # lip: holds the outer race, clears the hub shoulder
        lib.cyl((0, 0, z["brg"][0]), "z", bo + 0.1, bw + 0.01),  # bearing seat, pressed in from behind
        lib.cyl((0, 0, z["pins"][0]), "z", 2 * R + 0.6, z["brg"][0] - z["pins"][0] + 0.01),  # disc chamber, pins half exposed
        lib.cyl((0, 0, z["ledge"][0] - 0.01), "z", 2 * (R - pd / 2 - 1.0), z["ledge"][1] - z["ledge"][0] + 0.02),  # ledge hole
        lib.cyl((0, 0, z["cap"][1] - 1), "z", s["motor_d"] + 2.4, z["ledge"][0] - z["cap"][1] + 1.01),  # motor cavity
        lib.box(-4, 4, -s["D"] / 2 - 1, -s["motor_d"] / 2, z["cap"][1] - 1, z["cap"][1] + 8),  # phase-lead notch
    ]
    for x, y in _ring_xy(s["N"], R):
        tools.append(lib.cyl((x, y, z["pins"][0] - 0.01), "z", pd + 0.05, z["pins"][1] - z["pins"][0] + 0.2))  # press fit
    for x, y in _ring_xy(s["cap_n"], s["D"] / 2 - 3.5, math.pi / s["cap_n"]):
        tools.append(lib.cyl((x, y, z["cap"][1] - 0.01), "z", P.M3_INSERT, P.M3_INSERT_DEPTH + 0.01))
    return lib.cut(body, *tools)


def carrier(k: str) -> cq.Shape:
    """Flange + hub through the output bearing. Output screws come in from the front, heads below the flange face."""
    s, z = SIZES[k], Z(k)
    bi = s["out_brg"][0]
    flange = lib.cyl((0, 0, 0), "z", s["out_d"], s["FL"])
    shoulder = lib.cyl((0, 0, z["lip"][0] + 0.2), "z", bi + 4.0, -z["lip"][0] - 0.19)
    hub = lib.cyl((0, 0, z["brg"][0]), "z", bi - 0.05, z["lip"][0] + 0.2 - z["brg"][0] + 0.01)
    c = lib.fuse(flange, shoulder, hub)
    fb_i, fb_o, fb_w = s["front_brg"][:3]
    tools = [lib.cyl((0, 0, z["brg"][0] - 0.01), "z", fb_o + 0.05, fb_w + 0.01),  # front bearing of the eccentric shaft
             lib.cyl((0, 0, z["brg"][0] - 1), "z", fb_o - 3.0, 30)]  # through bore: grease, cable-free
    for x, y in _ring_xy(s["op_n"], s["op_r"]):
        tools.append(lib.cyl((x, y, z["brg"][0] - 1), "z", s["op_d"] + 0.3, 40))
        tools.append(lib.cyl((x, y, s["FL"] - 3.2), "z", s["op_d"] * 1.75 + 0.4, 4))  # screw head counterbore
    for x, y in _ring_xy(s["out_n"], s["out_pcd"] / 2, math.pi / s["out_n"]):
        tools.append(lib.cyl((x, y, s["FL"] - P.M3_INSERT_DEPTH), "z", P.M3_INSERT, P.M3_INSERT_DEPTH + 0.01))
    return lib.cut(c, *tools)


def spacer(k: str) -> cq.Shape:
    s, z = SIZES[k], Z(k)
    bi = s["out_brg"][0]
    r = lib.cyl((0, 0, z["spacer"][0]), "z", bi + 4.0, z["spacer"][1] - z["spacer"][0])
    tools = [lib.cyl((0, 0, z["spacer"][0] - 1), "z", s["front_brg"][0] + 4.0, 5)]
    for x, y in _ring_xy(s["op_n"], s["op_r"]):
        tools.append(lib.cyl((x, y, z["spacer"][0] - 1), "z", s["op_d"] + 0.3, 5))
    return lib.cut(r, *tools)


def carrier_back(k: str) -> cq.Shape:
    s, z = SIZES[k], Z(k)
    r = lib.cyl((0, 0, z["back"][0]), "z", 2 * (s["R"] - s["pin_d"] / 2 - 1.2), z["back"][1] - z["back"][0])
    cam = s["ecc_brg"][0] / 2 + s["e"]
    tools = [lib.cyl((0, 0, z["back"][0] - 1), "z", 2 * cam + 2.0, 20)]
    for x, y in _ring_xy(s["op_n"], s["op_r"]):
        tools.append(lib.cyl((x, y, z["back"][0] - 1), "z", s["op_d"] + 0.3, 20))
        h = cq.Workplane("XY").workplane(offset=z["back"][0] - 0.01).center(x, y).polygon(6, s["nut_af"] * 2 / math.sqrt(3)) \
            .extrude(s["nut_t"] + 0.2).val()
        tools.append(h)
    return lib.cut(r, *tools)


def ecc_hub(k: str) -> cq.Shape:
    """Input: flange on the rotor bell, neck through the ledge, two cams 180 degrees apart, nose in the front bearing."""
    s, z = SIZES[k], Z(k)
    cam_d = s["ecc_brg"][0]
    fb_i = s["front_brg"][0]
    d1, d2 = z["disc1"], z["disc2"]
    flange = lib.cyl((0, 0, z["motor"][1]), "z", s["rotor_pcd"] + 8.0, 2.5)
    neck = lib.cyl((0, 0, z["motor"][1] + 2.49), "z", cam_d - 2 * s["e"] - 1.0, d2[0] - z["motor"][1] - 2.48)
    cam2 = lib.cyl((-s["e"], 0, d2[0] - 0.01), "z", cam_d, d2[1] - d2[0] + 0.02)
    collar = lib.cyl((0, 0, d2[1]), "z", cam_d - 2 * s["e"] - 1.0, d1[0] - d2[1] + 0.01)
    cam1 = lib.cyl((s["e"], 0, d1[0] - 0.01), "z", cam_d, d1[1] - d1[0] + 0.02)
    nose = lib.cyl((0, 0, d1[1]), "z", fb_i, z["brg"][0] + s["front_brg"][2] - d1[1])
    h = lib.fuse(flange, neck, cam2, collar, cam1, nose)
    tools = []
    for x, y in _ring_xy(s["rotor_n"], s["rotor_pcd"] / 2, math.pi / 4):
        tools.append(lib.cyl((x, y, z["motor"][1] - 1), "z", P.M3, 12))
        tools.append(lib.cyl((x, y, z["motor"][1] + 2.5), "z", P.M3_HEAD, 30))
    return lib.cut(h, *tools)


def rear_cap(k: str) -> cq.Shape:
    """Closes the motor cavity. Stator screws, a pocket for the shaft magnet, the AS5600 and the ESC behind."""
    s, z = SIZES[k], Z(k)
    c0, c1 = z["cap"]
    body = lib.cyl((0, 0, c0), "z", s["D"], c1 - c0)
    wall = 2.4
    tools = [
        lib.cyl((0, 0, c0 - 1), "z", s["D"] - 2 * 7.0, c1 - c0 - 3.0 + 1),  # electronics bay, 3 mm floor under the stator
        lib.cyl((0, 0, c1 - 3.01), "z", 12.0, 3.1),  # shaft and magnet window
        lib.box(-5, 5, -s["D"] / 2 - 1, -s["D"] / 2 + 8.5, c0 - 1, c0 + 6),  # CAN and power exit
    ]
    for x, y in _ring_xy(s["stator_n"], s["stator_pcd"] / 2, math.pi / 4):
        tools.append(lib.cyl((x, y, c1 - 4), "z", P.M3, 5))
        tools.append(lib.cyl((x, y, c1 - 6), "z", P.M3_HEAD, 3.01))
    for x, y in _ring_xy(s["cap_n"], s["D"] / 2 - 3.5, math.pi / s["cap_n"]):
        tools.append(lib.cyl((x, y, c0 - 1), "z", P.M3, c1 - c0 + 2))
    del wall
    return lib.cut(body, *tools)


PRINTED = ("housing", "carrier", "spacer", "carrier_back", "disc1", "disc2", "ecc_hub", "rear_cap")
ON_CHILD = {"carrier", "spacer", "carrier_back", "screws"}  # turn with the output
PRINT_ROT = {"housing": (180, 0, 0), "carrier": (180, 0, 0), "spacer": (0, 0, 0), "carrier_back": (0, 0, 0),
             "disc1": (0, 0, 0), "disc2": (0, 0, 0), "ecc_hub": (0, 0, 0), "rear_cap": (180, 0, 0)}
LOOK = {"housing": "frame", "rear_cap": "frame", "carrier": "dark", "spacer": "dark", "carrier_back": "dark",
        "disc1": "accent", "disc2": "accent", "ecc_hub": "accent"}
NOTE = {
    "housing": "Ring pins press in from the front, then the output bearing from behind. PETG-CF or PLA; BHL prints PLA.",
    "carrier": "Output flange. Inserts take the child link. Screw heads sit below the face.",
    "spacer": "Clamps the bearing's inner race. Output screws pass through.",
    "carrier_back": "Nuts for the output screws, behind disc 2.",
    "disc1": "Cycloid disc, 15 lobes. Print 2 per actuator, 100% infill, 0.12 mm layers.",
    "disc2": "",
    "ecc_hub": "Eccentric input. Screws to the rotor bell. 100% infill.",
    "rear_cap": "Stator screws, magnet window, AS5600 and ESC bay. The parent link bolts through it.",
}


def printed(k: str):
    return {
        "housing": housing(k), "carrier": carrier(k), "spacer": spacer(k), "carrier_back": carrier_back(k),
        "disc1": disc(k, 1), "disc2": disc(k, 2), "ecc_hub": ecc_hub(k), "rear_cap": rear_cap(k),
    }


# ---------------------------------------------------------------- bought parts (local frame)

def bought(k: str):
    """(suffix, solid, look, kind, mass g, BOM key)."""
    s, z = SIZES[k], Z(k)
    bi, bo, bw, bname, bmass = s["out_brg"]
    ei, eo, ew, ename, emass = s["ecc_brg"]
    fi, fo, fw, fname, fmass = s["front_brg"]
    m0, m1 = z["motor"]
    # outrunner: stator base at the back, bell with fins forward
    bell = lib.tube_between("z", (0, 0), m0 + 4.0, m1, s["motor_d"], s["motor_d"] - 5.0)
    bell = lib.fuse(bell, lib.cut(lib.cyl((0, 0, m1 - 2.0), "z", s["motor_d"], 2.0), lib.cyl((0, 0, m1 - 3), "z", 12, 5)))
    stator = lib.fuse(lib.cyl((0, 0, m0), "z", s["motor_d"] - 6.0, 4.0), lib.cyl((0, 0, m0 + 3.99), "z", s["motor_d"] - 7.0, s["motor_h"] - 6.5))
    shaft = lib.cyl((0, 0, m0 - 0.5), "z", 4.0 if k == "c50" else 5.0, s["motor_h"] - 1.5)
    magnet = lib.cyl((0, 0, m0 - 3.0), "z", 6.0, 2.49)
    pins = lib.fuse(*[lib.cyl((x, y, z["pins"][0]), "z", s["pin_d"], z["pins"][1] - z["pins"][0]) for x, y in _ring_xy(s["N"], s["R"])])
    screws = []
    for x, y in _ring_xy(s["op_n"], s["op_r"]):
        screws.append(lib.cyl((x, y, z["back"][0] + 0.2), "z", s["op_d"], s["FL"] - 3.2 - z["back"][0] - 0.2))
        screws.append(lib.cyl((x, y, s["FL"] - 3.2), "z", s["op_d"] * 1.75, 3.0))
    c0, c1 = z["cap"]
    esc = lib.cbox(0, 3.0, c0 + 2.0 + ESC[2] / 2, ESC[0], ESC[1], ESC[2])
    enc = lib.cbox(0, 0, c1 - 3.0 - 0.5 - AS5600[2] / 2, AS5600[0], AS5600[1], AS5600[2])  # 0.5 mm + floor to the magnet
    out = [
        ("rotor", bell, "anodised", "actuator", s["motor_mass"] * 0.55, f"motor_{k}"),
        ("stator", lib.fuse(stator, shaft), "copper", "actuator", s["motor_mass"] * 0.45, ""),
        ("brg", lib.tube_between("z", (0, 0), *z["brg"], bo, bi), "steel", "metal", bmass, f"b{bname}"),
        ("ecc_brgs", lib.fuse(lib.tube_between("z", (s["e"], 0), *z["disc1"], eo, ei), lib.tube_between("z", (-s["e"], 0), *z["disc2"], eo, ei)),
         "steel", "metal", 2 * emass, f"b{ename}"),
        ("front_brg", lib.tube_between("z", (0, 0), z["brg"][0], z["brg"][0] + fw, fo, fi), "steel", "metal", fmass, f"b{fname}"),
        ("pins", pins, "steel", "metal", s["N"] * 7.85e-3 * math.pi * (s["pin_d"] / 2) ** 2 * (z["pins"][1] - z["pins"][0]), f"dowel_{k}"),
        ("screws", lib.fuse(*screws), "steel", "metal", s["op_n"] * 3.0, ""),
        ("magnet", magnet, "chrome", "electronics", 1.0, ""),
        ("encoder", enc, "pcb", "electronics", 3.0, "as5600"),
        ("esc", esc, "pcb_black", "electronics", 15.0, "esc"),
    ]
    return out


def mass_g(k: str) -> float:
    """Bought plus printed (at the robot's print fill), for the README table."""
    printed_g = sum(v.Volume() for v in printed(k).values()) / 1000 * P.DENSITY * 0.85
    return printed_g + sum(b[4] for b in bought(k))


# ---------------------------------------------------------------- placing an actuator in the robot

def frame_trsf(origin, zdir, xdir):
    import vendor as V

    return lambda shape: V.place([("", shape, "")], origin, xdir=xdir, zdir=zdir)[0][1]


def instance(prefix: str, k: str, origin, zdir, xdir, parent: str, child: str, group: str):
    """One placed actuator: (printed Parts, Bought items). origin is the centre of the output face."""
    from lib import Bought, Part

    place = frame_trsf(origin, zdir, xdir)
    parts, buys = [], []
    for sfx, shp in printed(k).items():
        pa = f"{k}_disc" if sfx.startswith("disc") else f"{k}_{sfx}"
        local = disc(k, 1) if sfx.startswith("disc") else shp
        infill = 100 if sfx.startswith("disc") or sfx == "ecc_hub" else 40
        parts.append(Part(f"{prefix}_{sfx}", place(shp), child if sfx in ON_CHILD else parent, group, color=LOOK[sfx],
                          note=NOTE[sfx], print_as=pa, print_solid=local, rot=PRINT_ROT[sfx], infill=infill, walls=5))
    for sfx, shp, look, kind, mass, key in bought(k):
        buys.append(Bought(f"{prefix}_{sfx}", place(shp), child if sfx in ON_CHILD else parent, group, kind, mass, key, look=look))
    s = SIZES[k]
    lib.hw(f"Ø{s['pin_d']:.0f} x {Z(k)['pins'][1] - Z(k)['pins'][0]:.0f} mm steel dowel (ring pin, {k})", s["N"])
    lib.hw(f"M{s['op_d']:.0f} socket head + nut (output pin, {k})", s["op_n"])
    lib.hw("M3 heat-set insert", s["out_n"] + s["cap_n"])
    lib.hw("M3x8 button head (stator, rotor)", s["stator_n"] + s["rotor_n"])
    return parts, buys


def rear_mount(k: str, origin, zdir, xdir, t: float = 5.0, extra: float = 0.0):
    """For the parent link: (plate behind the rear cap, screw holes to cut, keep-out envelope to cut).

    The cap screws run through the plate and the rear cap into the housing inserts. extra widens the plate.
    """
    s, z = SIZES[k], Z(k)
    place = frame_trsf(origin, zdir, xdir)
    r0 = -z["len"]
    plate = lib.cyl((0, 0, r0 - t), "z", s["D"] + extra, t)
    holes = [lib.cyl((x, y, r0 - t - 1), "z", P.M3, t + 2) for x, y in _ring_xy(s["cap_n"], s["D"] / 2 - 3.5, math.pi / s["cap_n"])]
    holes += [lib.cyl((x, y, r0 - t - 1), "z", P.M3_HEAD, 3.0) for x, y in _ring_xy(s["cap_n"], s["D"] / 2 - 3.5, math.pi / s["cap_n"])]
    holes.append(lib.box(-6, 6, -s["D"] / 2 - 1, -s["D"] / 2 + 14, r0 - t - 1, r0 + 0.5))  # cable exit, lines up with the cap's
    lib.hw(f"M3x{int(t + s['cap_h'] + 6)} socket head (rear mount, {k})", s["cap_n"])
    return place(plate), place(lib.fuse(*holes)), place(envelope(k))


def out_plate(k: str, origin, zdir, xdir, t: float = 5.0, d: float | None = None, center_hole: float = 0.0):
    """For the child link: (disc on the output flange, clearance holes with counterbores to cut)."""
    s = SIZES[k]
    place = frame_trsf(origin, zdir, xdir)
    z0 = s["FL"]
    plate = lib.cyl((0, 0, z0), "z", d or s["out_d"], t)
    holes = []
    for x, y in _ring_xy(s["out_n"], s["out_pcd"] / 2, math.pi / s["out_n"]):
        holes.append(lib.cyl((x, y, z0 - 1), "z", P.M3, t + 2))
        holes.append(lib.cyl((x, y, z0 + t - 3.0), "z", P.M3_HEAD, 40))
    if center_hole:
        holes.append(lib.cyl((0, 0, z0 - 1), "z", center_hole, t + 2))
    lib.hw(f"M3x{int(t + 4)} socket head (output flange, {k})", s["out_n"])
    return place(plate), place(lib.fuse(*holes))


def envelope(k: str, pad: float = 0.6) -> cq.Shape:
    """Local keep-out: the body and the turning flange."""
    s, z = SIZES[k], Z(k)
    return lib.fuse(lib.cyl((0, 0, -z["len"] - pad), "z", s["D"] + 2 * pad, z["len"] + pad),
                lib.cyl((0, 0, -0.5), "z", s["out_d"] + 2 * pad, s["FL"] + 0.5 + pad))


def check() -> list[str]:
    """Geometry sanity per size. Returns problems."""
    errs = []
    for k, s in SIZES.items():
        z = Z(k)
        R, r, e, N = s["R"], s["pin_d"] / 2, s["e"], s["N"]
        if R / (e * N) <= 1.2:
            errs.append(f"{k}: R/(eN) {R / (e * N):.2f} risks an undercut")
        p = _profile(k, 60) + np.array([e, 0.0])
        pins = np.array(_ring_xy(N, R))
        gap = [np.min(np.hypot(*(p - pc).T)) - r for pc in pins]
        if max(abs(g) for g in gap) > 0.02:
            errs.append(f"{k}: disc misses the pins by {max(abs(g) for g in gap):.3f} mm")
        root = min(np.hypot(*_profile(k).T))
        hole_out = s["op_r"] + s["op_d"] / 2 + e
        hole_in = s["op_r"] - s["op_d"] / 2 - e
        if root - hole_out < 2.5:
            errs.append(f"{k}: disc rim {root - hole_out:.1f} mm outside the output holes")
        if hole_in - s["ecc_brg"][1] / 2 < 2.0:
            errs.append(f"{k}: web {hole_in - s['ecc_brg'][1] / 2:.1f} mm between the bearing seat and the output holes")
        if s["motor_d"] / 2 + 1.2 + 1.5 > s["D"] / 2 - 3.5 - P.M3_INSERT / 2:
            errs.append(f"{k}: cap inserts break into the motor cavity")
        if s["out_pcd"] / 2 + P.M3_INSERT / 2 + 1.0 > s["out_brg"][0] / 2:
            errs.append(f"{k}: flange inserts leave the hub")
        if z["back"][1] - z["back"][0] < s["nut_t"] + 0.5:
            errs.append(f"{k}: back ring thinner than its nuts")
        if s["out_brg"][1] + 8 > s["D"]:
            errs.append(f"{k}: housing wall thin at the bearing")
    return errs


if __name__ == "__main__":
    for k in SIZES:
        z = Z(k)
        s = SIZES[k]
        print(f"{k}: Ø{s['D']:.0f} x {z['len'] + s['FL']:.1f} mm, {mass_g(k):.0f} g, "
              f"{s['tau_rated']}/{s['tau_peak']} N·m rated/peak, {s['vel']} rad/s")
    print(check() or "geometry ok")

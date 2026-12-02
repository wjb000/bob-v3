"""Smooth integrated arm shells: thin-wall, load-tapered limbs.

A1-B cans sit in flush joint housings (OD = can + 2×wall + clearance).
Between the joints the shell tapers to a slimmer mid-section sized for
stiffness, not a constant-diameter tube. Clamshell halves print on the
split face and fit a 200 mm bed. Black PETG, a thin lime ring at each seam.
"""

from __future__ import annotations

import cadquery as cq

import params as P
from lib import box, cut, cyl_between, fuse, hw
from arm import E, J3_FACE_Z, S, W, X0, Y0

# Joint housings wrap the can tightly. Mid-limb is slimmer (bending stiffness).
WALL = 2.4
CLEAR = 1.0
D_L = 80.0 + 2 * WALL + 2 * CLEAR   # 86.8 → 86
D_L = 86.0
D_M = 86.0
D_S = 74.0
D_UA_MID = 54.0
D_FA_MID = 48.0
SEAM = 1.6
RING_T = 1.2
RING_OD = 0.8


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


def capsule_x(y, z, x0, x1, d):
    lo, hi = (x0, x1) if x0 < x1 else (x1, x0)
    r = d / 2
    if hi - lo <= d + 0.5:
        return ball((lo + hi) / 2, y, z, d)
    return fuse(cyl_between("x", (y, z), lo + r, hi - r, d),
                ball(lo + r, y, z, d), ball(hi - r, y, z, d))


def _bore_z(x, y, z0, z1, d):
    lo, hi = (min(z0, z1), max(z0, z1))
    return cyl_between("z", (x, y), lo - 1, hi + 1, d)


def _fillet(s, r):
    try:
        out = s.edges().fillet(r)
        return out if out.Volume() > 1 else s
    except Exception:  # noqa: BLE001
        return s


def pod_x(y, z, x0, x1, d, p=3.0, k=17):
    """Smooth egg-shaped cap of revolution about an x axis (superellipse profile), no seams or flats."""
    xc, L, R = (x0 + x1) / 2, (x1 - x0) / 2, d / 2
    ws = []
    for i in range(k):
        t = -0.96 + 1.92 * i / (k - 1)
        r = R * (1 - abs(t) ** p) ** (1 / p)
        ws.append(cq.Wire.makeCircle(r, cq.Vector(xc + t * L, y, z), cq.Vector(1, 0, 0)))
    return cq.Solid.makeLoft(ws, False)


SHOULDER_POD = (X0 - 70, X0 + 64, D_L + 3.0, 5.0)  # x0, x1, diameter, superellipse power: 2.7 mm over the J2 seat


def shoulder_shell():
    """Compact pod around the J2 (shoulder roll) L can, flush with the torso seam."""
    # Long enough to be a real capsule (not a single ball), so both clamshells have wall.
    # Shoulder cap: a body of revolution about the roll axis, so it clears the arm at every roll angle.
    body = pod_x(Y0, S, *SHOULDER_POD)
    body = cut(body, box(-200, 200, -200, P.TORSO_HW + SEAM, 0, 800))
    body = cut(body, cyl_between("x", (Y0, S), X0 - 8, X0 + 32, D_L - 8))
    body = cut(body, cyl_between("x", (Y0, S), X0 - 44, X0 + 8, 80.0))
    body = cut(body, box(X0 - 16, X0 + 8, P.TORSO_HW + SEAM, P.J1_FACE_Y + 14, S - 6, S + 6))
    hw("M3x12 socket head (shoulder shell)", 4)
    hw("M3 heat-set insert", 4)
    return body


def yaw_shell():
    """Short drum on link 2 around the upper-arm yaw (M) joint."""
    z0, z1 = J3_FACE_Z - 10, S - 24
    body = capsule_z(X0, Y0, z0, z1, D_M)
    body = cut(body, _bore_z(X0, Y0, J3_FACE_Z - 16, J3_FACE_Z + 2, D_M - 10))
    body = cut(body, _bore_z(X0, Y0, z0 + 14, z1 - 14, 80.0))
    x0, x1, dd, pw = SHOULDER_POD
    body = cut(body, pod_x(Y0, S, x0 - SEAM, x1 + SEAM, dd + 2 * SEAM, pw))  # clears the shoulder cap
    body = max(body.Solids(), key=lambda x: x.Volume())  # drop slivers left at the cap's waist
    body = cut(body, box(-200, 200, -200, P.TORSO_HW + SEAM, 0, 800))
    hw("M3x12 socket head (yaw shell)", 4)
    hw("M3 heat-set insert", 4)
    return body


def upper_arm_shell():
    """Tapered upper arm: M housings at yaw and elbow, slim mid-section."""
    mid_z = (J3_FACE_Z + E) / 2
    body = fuse(
        taper_z(X0, Y0, J3_FACE_Z, D_M - 2, mid_z, D_UA_MID),
        taper_z(X0, Y0, mid_z, D_UA_MID, E + 6, D_M - 2),
        cyl_between("z", (X0, Y0), mid_z - 6, mid_z + 6, D_UA_MID),
        cyl_between("y", (X0, E), Y0 - 26, Y0 + 26, D_M),
    )
    inner = fuse(
        taper_z(X0, Y0, J3_FACE_Z + 4, D_M - 2 - 2 * WALL, mid_z, D_UA_MID - 2 * WALL),
        taper_z(X0, Y0, mid_z, D_UA_MID - 2 * WALL, E + 10, D_M - 2 - 2 * WALL),
    )
    body = cut(body, inner)
    body = cut(body, cyl_between("y", (X0, E), Y0 - 44, Y0 + 44, 80.0))
    body = cut(body, cyl_between("y", (X0, E), Y0 - 50, Y0 + 8, D_M - 8))
    # closed inboard end over the elbow drive's rear cap (the boss side is outboard)
    body = fuse(body, cyl_between("y", (X0, E), Y0 - 28.4, Y0 - 25.5, D_M))
    hw("M3x16 socket head (upper-arm shell)", 6)
    hw("M3 heat-set insert", 6)
    return body


def forearm_shell():
    """Tapered forearm: slim mid, modest wrist-pitch housing, clear of the elbow."""
    z_top = E - (D_M / 2 + SEAM)  # 113, below the elbow housing
    z_bot = W + 8
    mid_z = (z_top + z_bot) / 2
    body = fuse(
        taper_z(X0, Y0, z_top, D_FA_MID + 4, mid_z, D_FA_MID),
        taper_z(X0, Y0, mid_z, D_FA_MID, z_bot, D_S - 2),
        cyl_between("z", (X0, Y0), mid_z - 6, mid_z + 6, D_FA_MID),
        cyl_between("y", (X0, W), Y0 - 22, Y0 + 22, D_S),
        cyl_between("z", (X0, Y0), W, z_bot + 2, D_S - 2),  # overlap so the wrist housing unions
    )
    inner = fuse(
        taper_z(X0, Y0, z_top - 2, D_FA_MID + 4 - 2 * WALL, mid_z, D_FA_MID - 2 * WALL),
        taper_z(X0, Y0, mid_z, D_FA_MID - 2 * WALL, z_bot + 2, D_S - 2 - 2 * WALL),
    )
    body = cut(body, inner)
    body = cut(body, cyl_between("y", (X0, W), Y0 - 36, Y0 + 36, 68.0))
    body = fuse(body, cyl_between("y", (X0, W), Y0 - 24.4, Y0 - 21.5, D_S))  # closed inboard end
    hw("M3x16 socket head (forearm shell)", 6)
    hw("M3 heat-set insert", 6)
    return body


def wrist_cuff():
    """Short cuff on link 5, below the wrist-pitch housing, clear of the palm."""
    z1 = W - (D_S / 2 + SEAM)  # just below the wrist-pitch housing
    z0 = z1 - 30
    body = cyl_between("z", (X0, Y0), z0, z1, D_S - 6)
    body = cut(body, cyl_between("z", (X0, Y0), z0 - 1, z1 + 1, D_S - 6 - 2 * WALL))
    hw("M3x10 socket head (wrist cuff)", 4)
    hw("M3 heat-set insert", 4)
    return body


def elbow_cover():
    """Forearm side: smooth disc over the elbow drive's output boss, turns with the forearm."""
    from arm import J4_FACE_Y
    return _fillet(cyl_between("y", (X0, E), J4_FACE_Y + 5.0, J4_FACE_Y + 7.4, D_M - 2), 1.0)


def wrist_cover():
    """Wrist side: disc over the wrist-pitch output boss, turns with link 5."""
    return _fillet(cyl_between("y", (X0, W), Y0 + 22.5, Y0 + 24.9, D_S - 2), 1.0)


def _ring_y(x, y, z, d, t=RING_T):
    return cut(cyl_between("y", (x, z), y - t / 2, y + t / 2, d + RING_OD),
               cyl_between("y", (x, z), y - t / 2 - 1, y + t / 2 + 1, d - 1.2))


def _ring_z(x, y, z, d, t=RING_T):
    return cut(cyl_between("z", (x, y), z - t / 2, z + t / 2, d + RING_OD),
               cyl_between("z", (x, y), z - t / 2 - 1, z + t / 2 + 1, d - 1.2))


def _halves_x(solid, name):
    a = split_keep(solid, box(-500, X0, -500, 500, -500, 2000), f"{name}_a")
    b = split_keep(solid, box(X0, 500, -500, 500, -500, 2000), f"{name}_b")
    return a, b


def parts_left():
    n_half = "Clamshell half of the tapered limb shell. Prints on the split face. M3 into heat-set inserts. The actuator sits inside; cables run in the wall."
    out = []
    for name, solid, link in (
        ("shoulder_shell", shoulder_shell(), "link1"),
        ("yaw_shell", yaw_shell(), "link2"),
        ("upper_arm_shell", upper_arm_shell(), "link3"),
        ("forearm_shell", forearm_shell(), "link4"),
        ("wrist_cuff", wrist_cuff(), "link5"),
    ):
        a, b = _halves_x(solid, name)
        out.append((f"{name}_a", a, link, n_half))
        out.append((f"{name}_b", b, link, n_half))
    out.append(("elbow_cover", elbow_cover(), "link4", "Elbow cover disc over the output boss, flush, turns with the forearm. Two M3 into the forearm adapter."))
    out.append(("wrist_cover", wrist_cover(), "link5", "Wrist cover disc over the wrist-pitch boss, flush. Two M3."))
    out.append(("seam_elbow", _ring_y(X0, Y0, E, D_M - 2), "link3",
                "Thin lime joint ring at the elbow."))
    out.append(("seam_wrist", _ring_y(X0, Y0, W, D_S - 2), "link4",
                "Thin lime joint ring at the wrist pitch."))
    out.append(("seam_yaw", _ring_z(X0, Y0, J3_FACE_Z, D_M - 2), "link2",
                "Thin lime joint ring at the upper-arm yaw."))
    return out

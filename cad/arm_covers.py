"""Smooth integrated arm shells: the A1-B actuators sit inside continuous
capsule limbs, not on thin links with exposed cans and brackets.

Each shell is a clamshell that prints on the split face (fits a 200 mm bed),
screws together with M3 into heat-set inserts, and leaves a circular seam at
the joint so the next link can turn through its full range. Cables run in a
channel inside the wall. Black PETG, a slim lime ring at each joint seam.

Replaces the earlier add-on covers. Structural cups inside stay for now and
are hidden by the shells.
"""

from __future__ import annotations

import cadquery as cq

import params as P
from lib import box, cut, cyl, cyl_between, fuse, hw
from arm import E, J3_FACE_Z, S, W, X0, Y0

# Outer diameters: a few mm over the A1-B can (L/M = Ø80, S = Ø68).
D_SH = 94.0   # shoulder roll (L)
D_UA = 90.0   # upper arm (M at elbow and yaw)
D_FA = 80.0   # forearm (S at the wrist, M at the elbow output)
D_WR = 74.0   # wrist cuff
WALL = 3.0
SEAM = 1.6    # circular joint gap so the child can turn
RING_T = 3.0  # lime accent ring thickness (axial)
RING_OD = 2.0 # ring sticks out of the shell by this



def split_keep(full, region, name):
    """Intersect a shell; fuse any islands so a hollow clamshell still counts as one part."""
    piece = full.intersect(region)
    solids = [s for s in piece.Solids() if s.Volume() > 1]
    if not solids:
        raise ValueError(f"{name}: empty")
    out = solids[0]
    for s in solids[1:]:
        out = fuse(out, s)
    leftover = [s for s in out.Solids() if s.Volume() > 1]
    if len(leftover) > 1:
        # Short ribs between island centres — enough to print as one part,
        # not a slab that would fill the actuator cavity.
        acc = leftover[0]
        for s in leftover[1:]:
            c0 = acc.CenterOfBoundBox()
            c1 = s.CenterOfBoundBox()
            v = cq.Vector(c1.x - c0.x, c1.y - c0.y, c1.z - c0.z)
            h = v.Length
            if h < 0.8:
                acc = fuse(acc, s)
                continue
            bar = cq.Solid.makeCylinder(5.0, h, cq.Vector(c0.x, c0.y, c0.z), v)
            acc = fuse(acc, s, bar)
        out = acc
    return out



def ball(x, y, z, d):
    return cq.Workplane("XY").transformed(offset=cq.Vector(x, y, z)).sphere(d / 2).val()


def capsule_z(x, y, z0, z1, d):
    lo, hi = (z0, z1) if z0 < z1 else (z1, z0)
    r = d / 2
    if hi - lo <= d + 0.5:
        return ball(x, y, (lo + hi) / 2, d)
    return fuse(cyl_between("z", (x, y), lo + r, hi - r, d), ball(x, y, lo + r, d), ball(x, y, hi - r, d))


def capsule_x(y, z, x0, x1, d):
    lo, hi = (x0, x1) if x0 < x1 else (x1, x0)
    r = d / 2
    body = cyl_between("x", (y, z), lo + r, hi - r, d)
    return fuse(body, ball(lo + r, y, z, d), ball(hi - r, y, z, d))


def _bore_z(x, y, z0, z1, d):
    lo, hi = (min(z0, z1), max(z0, z1))
    return cyl_between("z", (x, y), lo - 1, hi + 1, d)


def _fillet(s, r):
    try:
        out = s.edges().fillet(r)
        return out if out.Volume() > 1 else s
    except Exception:  # noqa: BLE001
        return s


def shoulder_shell():
    """Rounded pod around the J2 (shoulder roll) L actuator, on link 1."""
    # J2 face is at x = J2_FACE_X, axis X, housing runs toward -X.
    x_out, x_in = X0 + 28, X0 - 58
    body = capsule_x(Y0, S, x_in, x_out, D_SH)
    # blend toward the J1 output (inboard, −Y), stopping at a clean circular seam on the torso
    blend = capsule_x((P.J1_FACE_Y + 24 + Y0) / 2, S, X0 - 18, X0 + 22, 70.0)
    body = fuse(body, blend)
    # do not eat into the torso shell (torso_upper goes out to TORSO_HW)
    body = cut(body, box(-200, 200, -200, P.TORSO_HW + SEAM, 0, 800))
    # circular mouth where the clevis / upper-yaw drum turns (around X through the shoulder)
    mouth = cyl_between("x", (Y0, S), X0 - 8, X0 + 36, D_SH - 8)
    body = cut(body, mouth)
    # inner cavity for the L can
    body = cut(body, cyl_between("x", (Y0, S), X0 - 40, X0 + 4, 82.0))
    # cable lane toward the torso, starting outboard of the torso seam
    body = cut(body, box(X0 - 20, X0 + 10, P.J1_FACE_Y + SEAM, P.J1_FACE_Y + 16, S - 8, S + 8))
    hw("M3x12 socket head (shoulder shell)", 4)
    hw("M3 heat-set insert", 4)
    return _fillet(body, 2.0)


def yaw_shell():
    """Short drum on link 2 around the upper-arm yaw (M) joint."""
    z0, z1 = J3_FACE_Z - 8, S - 18
    body = capsule_z(X0, Y0, z0, z1, D_UA)
    # open a circular seam at the yaw axis (z) so link 3 can spin
    body = cut(body, _bore_z(X0, Y0, J3_FACE_Z - 20, J3_FACE_Z + 2, D_UA - 10))
    body = cut(body, _bore_z(X0, Y0, z0 + 8, z1 - 8, 82.0))
    # clearance for the shoulder roll child boss (axis X)
    body = cut(body, cyl_between("x", (Y0, S), X0 - 40, X0 + 40, D_SH - 6))
    body = cut(body, box(-200, 200, -200, P.TORSO_HW + SEAM, 0, 800))
    hw("M3x12 socket head (yaw shell)", 4)
    hw("M3 heat-set insert", 4)
    return _fillet(body, 2.0)


def upper_arm_shell():
    """Capsule from the yaw joint down to the elbow, on link 3. The elbow M can lives in the lower bulge."""
    z_top, z_bot = J3_FACE_Z + 6, E - 6
    body = capsule_z(X0, Y0, z_bot, z_top, D_UA)
    # slightly slimmer mid so it doesn't read as a pipe
    mid = capsule_z(X0, Y0, E + 40, J3_FACE_Z - 30, D_UA - 8)
    body = fuse(body, mid)
    # elbow joint fairing (axis Y)
    elbow = cyl_between("y", (X0, E), Y0 - 50, Y0 + 50, D_UA)
    body = fuse(body, elbow)
    # cavities
    body = cut(body, _bore_z(X0, Y0, E + 16, J3_FACE_Z - 16, 82.0))
    body = cut(body, cyl_between("y", (X0, E), Y0 - 52, Y0 + 52, 82.0))
    # circular seam at the elbow so the forearm can swing
    body = cut(body, cyl_between("y", (X0, E), Y0 - 56, Y0 + 8, D_UA - 8))
    hw("M3x16 socket head (upper-arm shell)", 6)
    hw("M3 heat-set insert", 6)
    return _fillet(body, 2.0)


def forearm_shell():
    """Capsule from the elbow to the wrist, on link 4."""
    # Stop short of the elbow housing on the upper arm: a circular seam at the elbow.
    z_top, z_bot = E - (D_UA / 2 + SEAM) + 8, W + 8
    body = capsule_z(X0, Y0, z_bot, z_top, D_FA)
    mid = capsule_z(X0, Y0, W + 40, E - (D_UA / 2 + 16), D_FA - 6)
    body = fuse(body, mid)
    # wrist-pitch fairing (axis Y at W) — this is the parent housing for the S/M can
    wrist = cyl_between("y", (X0, W), Y0 - 44, Y0 + 44, D_FA)
    body = fuse(body, wrist)
    body = cut(body, _bore_z(X0, Y0, W + 6, z_top - 4, 70.0))
    body = cut(body, cyl_between("y", (X0, W), Y0 - 46, Y0 + 46, 70.0))
    # scoop a full circular clearance around the upper-arm elbow housing
    body = cut(body, cyl_between("y", (X0, E), Y0 - 80, Y0 + 80, D_UA + 2 * SEAM))
    body = cut(body, ball(X0, Y0, E, D_UA + 2 * SEAM))
    hw("M3x16 socket head (forearm shell)", 6)
    hw("M3 heat-set insert", 6)
    return _fillet(body, 2.0)


def wrist_cuff():
    """Short cuff on link 5 around the wrist-roll S actuator."""
    # Child of wrist pitch: sit just below the forearm's wrist housing, clean circular face.
    z1 = W - (D_FA / 2 + SEAM)
    z0 = z1 - 44
    body = capsule_z(X0, Y0, z0, z1 + 6, D_WR)
    body = cut(body, _bore_z(X0, Y0, z0 + 10, z1 - 2, D_WR - 2 * WALL))
    body = cut(body, cyl_between("y", (X0, W), Y0 - 80, Y0 + 80, D_FA + 2 * SEAM))
    body = cut(body, ball(X0, Y0, W, D_FA + 2 * SEAM))
    hw("M3x10 socket head (wrist cuff)", 4)
    hw("M3 heat-set insert", 4)
    return _fillet(body, 2.0)


def _ring_y(x, y, z, d, t=RING_T):
    """Slim lime accent ring, axis Y (elbow / wrist pitch / shoulder-ish)."""
    return cut(cyl_between("y", (x, z), y - t / 2, y + t / 2, d + RING_OD),
               cyl_between("y", (x, z), y - t / 2 - 1, y + t / 2 + 1, d - 1.5))


def _ring_z(x, y, z, d, t=RING_T):
    return cut(cyl_between("z", (x, y), z - t / 2, z + t / 2, d + RING_OD),
               cyl_between("z", (x, y), z - t / 2 - 1, z + t / 2 + 1, d - 1.5))


def _halves_x(solid, name):
    a = split_keep(solid, box(-500, X0, -500, 500, -500, 2000), f"{name}_a")
    b = split_keep(solid, box(X0, 500, -500, 500, -500, 2000), f"{name}_b")
    return a, b


def parts_left():
    """(name, solid, link, note) for the left arm; arm.parts() mirrors to the right."""
    n_half = "Clamshell half of the integrated limb shell. Prints on the split face. M3 into heat-set inserts. The actuator sits inside; cables run in the wall channel."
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
    # lime seam rings (printed, glued or snapped into the groove)
    out.append(("seam_elbow", _ring_y(X0, Y0, E, D_UA - 2), "link3",
                "Lime joint ring at the elbow. PETG, 100% infill, snaps over the circular seam."))
    out.append(("seam_wrist", _ring_y(X0, Y0, W, D_FA - 2), "link4",
                "Lime joint ring at the wrist pitch."))
    out.append(("seam_yaw", _ring_z(X0, Y0, J3_FACE_Z, D_UA - 2), "link2",
                "Lime joint ring at the upper-arm yaw."))
    return out

"""Bob v3 Legged: pelvis and two 6-DOF legs, same A1-B actuator family as the arms.

Replaces the wheeled base and the telescoping column. The upper body (torso, arms,
head) is unchanged and sits on the pelvis at the same height as the wheeled robot
with the column nearly at the top (470 mm of lift), so the shoulder is at 880 mm.

Each leg, hip to toe:
  hip yaw     M   axis Z
  hip roll    L   axis X
  hip pitch   L   axis Y
  knee        L   axis Y
  ankle pitch L   axis Y
  ankle roll  M   axis X

L on the three gravity joints and the ankle pitch so a 1 kg reach and a single-leg
stand stay inside continuous torque (see sim/check_legged.py). No XL size.
Same housing bolt circle, output boss and cable daisy-chain as cad/actuators.py.
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

import params as P
from lib import Bought, Joint, Part, box, cut, cyl, fuse, hw, rrect

STANDING_LIFT_M = 0.470
STANDING_LIFT_MM = STANDING_LIFT_M * 1000.0
HIP_Z = P.SHOULDER_Z0 + STANDING_LIFT_MM - P.TORSO_BELOW  # 710 mm, torso bottom
HIP_Y = 90.0
HIP_X = P.SHOULDER_X
THIGH = 350.0
SHANK = 320.0
FOOT_H = 40.0
FOOT_L = 180.0
FOOT_BACK = 50.0
FOOT_W = 80.0
KNEE_Z = HIP_Z - THIGH
ANKLE_Z = KNEE_Z - SHANK

YAW_Z = HIP_Z + 8.0
ROLL_Z = HIP_Z - 8.0
PITCH_Z = HIP_Z - 36.0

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
    "hip_pitch": -0.12,
    "knee": 0.24,
    "ankle_pitch": -0.12,
    "ankle_roll": 0.0,
}


def _mirr(s):
    return s.mirror("XZ", (0, 0, 0))


def pelvis() -> cq.Solid:
    top = HIP_Z + 18.0
    bot = HIP_Z - 48.0
    body = rrect(HIP_X, 0, bot, top, 90, 2 * HIP_Y + 30, 18)
    shelf = rrect(HIP_X, 0, HIP_Z, HIP_Z + 8.0, 80, 80, 10)
    body = fuse(body, shelf)
    for sy in (1, -1):
        body = fuse(body, cyl((HIP_X, sy * HIP_Y, HIP_Z - 10), "z", 86.0, 36.0))
    for dy in (-P.CAP_BOLT, P.CAP_BOLT):
        body = cut(body, cyl((HIP_X, dy, HIP_Z - 2), "z", P.M5, 16))
        hw("M5x16 socket head (torso to pelvis)", 1)
    body = cut(body, cyl((HIP_X, 0, bot - 1), "z", 28.0, top - bot + 2))
    return body


def thigh(side: str) -> cq.Solid:
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    bar = box(HIP_X - 22, HIP_X + 22, y - 18, y + 18, KNEE_Z + 40, PITCH_Z - 8)
    hip = cyl((HIP_X, y, PITCH_Z - 8), "z", 86.0, 16)
    knee = cyl((HIP_X, y, KNEE_Z + 24), "z", 86.0, 20)
    return fuse(bar, hip, knee)


def shank(side: str) -> cq.Solid:
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    bar = box(HIP_X - 20, HIP_X + 20, y - 16, y + 16, ANKLE_Z + 36, KNEE_Z - 8)
    knee = cyl((HIP_X, y, KNEE_Z - 8), "z", 86.0, 16)
    ankle = cyl((HIP_X, y, ANKLE_Z + 20), "z", 86.0, 18)
    return fuse(bar, knee, ankle)


def foot(side: str) -> cq.Solid:
    sy = 1 if side == "l" else -1
    y = sy * HIP_Y
    sole = box(HIP_X - FOOT_BACK, HIP_X + (FOOT_L - FOOT_BACK), y - FOOT_W / 2, y + FOOT_W / 2, 2.0, FOOT_H)
    return cut(sole, box(HIP_X - FOOT_BACK - 1, HIP_X + (FOOT_L - FOOT_BACK) + 1,
                         y - FOOT_W / 2 - 1, y + FOOT_W / 2 + 1, -1, 8.0))


def parts() -> list[Part]:
    out = [Part("pelvis", pelvis(), "base", "base", color="frame",
                note="Torso bolts to the top on the column-cap M5 pattern. Hip yaw units bolt under each side.")]
    for side in ("l", "r"):
        sfx = (lambda s: s) if side == "l" else _mirr
        out.append(Part(f"thigh_{side}", sfx(thigh("l")) if side == "r" else thigh("l"),
                        f"{side}_thigh", "base", color="shell",
                        note="Hip pitch output to the knee housing. Print as a pair, 5 walls, 30% infill."))
        out.append(Part(f"shank_{side}", sfx(shank("l")) if side == "r" else shank("l"),
                        f"{side}_shank", "base", color="shell",
                        note="Knee output to the ankle pitch housing."))
        out.append(Part(f"foot_{side}", sfx(foot("l")) if side == "r" else foot("l"),
                        f"{side}_foot", "base", color="dark",
                        note="Ankle roll output. Rubber pad glued to the sole."))
    return out


def bought() -> list[Bought]:
    import vendor as V
    out = []
    for side, sy in (("l", 1), ("r", -1)):
        y = sy * HIP_Y
        pad = box(HIP_X - FOOT_BACK, HIP_X + (FOOT_L - FOOT_BACK), y - FOOT_W / 2, y + FOOT_W / 2, 0.0, 8.0)
        out += V.boughts(f"foot_pad_{side}", [("", pad, "rubber")], f"{side}_foot", "base", "wheel", 80, "footpad")
    return out


def joints() -> list[Joint]:
    L = LIMITS
    out = []
    for side, sy in (("l", 1), ("r", -1)):
        y = sy * HIP_Y
        raw = [
            ("hip_yaw", "base", "hip_yaw", (HIP_X, y, YAW_Z), (0, 0, 1), "a1b_M"),
            ("hip_roll", "hip_yaw", "hip_roll", (HIP_X, y, ROLL_Z), (1, 0, 0), "a1b_L"),
            ("hip_pitch", "hip_roll", "thigh", (HIP_X, y, PITCH_Z), (0, 1, 0), "a1b_L"),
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
        "hip_pitch": ((HIP_X, HIP_Y, PITCH_Z), (0, 1, 0), (0, 0, -1), "L", "hip_roll", "thigh"),
        "knee": ((HIP_X, HIP_Y, KNEE_Z), (0, -1, 0), (0, 0, 1), "L", "thigh", "shank"),
        "ankle_pitch": ((HIP_X, HIP_Y, ANKLE_Z), (0, -1, 0), (0, 0, 1), "L", "shank", "ankle"),
        "ankle_roll": ((HIP_X, HIP_Y, ANKLE_Z + 4.0), (1, 0, 0), (0, 0, 1), "M", "ankle", "foot"),
    }

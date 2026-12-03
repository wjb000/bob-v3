"""The whole robot: parts, bought envelopes, links, joints, poses, forward kinematics.

The pelvis is the root link and stays at the origin in every CAD pose. A pose with bent knees lifts the
feet off z = 0 here; the sim drops the whole robot until the soles touch the floor.
"""

from __future__ import annotations

import math

import numpy as np

import params as P
import arm
import body
import head
import leg
from lib import HARDWARE, Joint, Part

ROOT = "pelvis"


def joints() -> list[Joint]:
    out = []
    out += leg.joints("l")
    out += leg.joints("r")
    out += body.joints()
    out += head.joints()
    out += arm.joints("l")
    out += arm.joints("r")
    return out


def parts() -> list[Part]:
    HARDWARE.clear()
    out = []
    out += body.parts()
    out += leg.parts("l")
    out += leg.parts("r")
    out += head.parts()
    out += arm.parts("l")
    out += arm.parts("r")
    return out


def bought():
    return body.bought() + leg.bought("l") + leg.bought("r") + head.bought() + arm.bought("l") + arm.bought("r")


def joiners():
    """Placed joiner tabs: (link, solid). The humanoid's shells use seam bolts instead."""
    return []


def both(**kw):
    """Same value on both sides (the legs and arms mirror, so the angles are equal)."""
    return {f"{s}_{k}": v for s in ("l", "r") for k, v in kw.items()}


def legs(hip=0.0, knee=0.0, side=None, roll=0.0):
    """Feet flat: ankle pitch = -(hip + knee), ankle roll = -hip roll."""
    d = dict(hip_pitch=hip, knee=knee, ankle_pitch=-(hip + knee), hip_roll=roll, ankle_roll=-roll)
    if side:
        return {f"{side}_{k}": v for k, v in d.items()}
    return both(**d)


STAND = legs(-0.25, 0.5)
SHIFT = math.asin(P.HIP_Y / (P.HR_Z - P.ANKLE_Z))  # leg lean that puts one foot under the pelvis centre
ARMS_REST = both(shoulder_pitch=-0.15, shoulder_roll=0.08, elbow=-0.55, wrist_pitch=0.25, gripper=0.012, gripper_b=0.012)
HOME = {**STAND, **ARMS_REST, "head_tilt": 0.2}

# A pose is a dict joint name -> value (rad or m). Missing joints are zero.
POSES = {
    "zero": {},
    "home": HOME,
    # reach poses; sim/check.py solves the exact hand targets, these are the starting guesses it refines
    "counter": {**STAND, "head_tilt": 0.5, **both(shoulder_pitch=-1.1, shoulder_roll=0.0, elbow=-0.9, wrist_pitch=0.9,
                                                  gripper=0.03, gripper_b=0.03)},
    "floor": {**legs(-1.25, 2.0), "head_tilt": 0.55, **both(shoulder_pitch=-0.9, shoulder_roll=0.05, elbow=-0.3, wrist_pitch=0.6,
                                                             gripper=0.03, gripper_b=0.03)},
    "shelf": {**legs(-0.05, 0.1), "head_tilt": -0.35, **both(shoulder_pitch=-2.6, shoulder_roll=0.05, elbow=-0.5, wrist_pitch=1.3,
                                                             gripper=0.03, gripper_b=0.03)},
    "wave": {**STAND, "head_pan": 0.35, "head_tilt": 0.1, **ARMS_REST, "l_shoulder_pitch": -0.25, "l_shoulder_roll": 1.45,
             "l_upper_arm_yaw": 0.0, "l_elbow": -1.4, "l_wrist_pitch": 0.0},
    # standing on the right leg: both legs lean so the right foot is under the CoM, the left knee comes up
    "step": {**legs(-0.25, 0.5, "r", roll=-SHIFT), **legs(-0.75, 1.3, "l", roll=SHIFT), **ARMS_REST,
             "r_shoulder_pitch": -0.35, "l_shoulder_pitch": 0.25, "head_tilt": 0.2},
}

# Extra poses the CAD interference check runs: every joint's limits, a few at a time.
LIM = P.LIMITS
CHECK_POSES = {
    "squat_deep": {**legs(-1.3, LIM["knee"][1]), **ARMS_REST},
    "knee_up": {**both(hip_pitch=LIM["hip_pitch"][0], knee=1.5), **ARMS_REST},
    # One leg at a time: a leg swung in, or toed in, while the other stands straight meets it (see README, interlocks).
    "kick_back": {"l_hip_pitch": LIM["hip_pitch"][1], "l_hip_yaw": LIM["hip_yaw"][1], "l_hip_roll": 0.1},
    "split_out": {"l_hip_roll": LIM["hip_roll"][1], "l_hip_yaw": LIM["hip_yaw"][0], "l_hip_pitch": -0.5, "l_knee": 1.0,
                  "l_shoulder_roll": 0.9},  # the arm lifts clear first: past 0.15 rad of abduction the thigh reaches a hanging hand
    "lean": {**legs(-0.25, 0.5), "l_hip_roll": 0.2, "r_hip_roll": -0.2, "l_ankle_roll": -0.2, "r_ankle_roll": 0.2, **ARMS_REST},
    "toe_in": {"l_hip_yaw": LIM["hip_yaw"][0], "l_hip_pitch": -0.3, "l_knee": 0.6, "l_ankle_pitch": -0.3},
    "toe_up": {**both(ankle_pitch=LIM["ankle_pitch"][0], ankle_roll=LIM["ankle_roll"][1])},
    "toe_down": {**both(ankle_pitch=LIM["ankle_pitch"][1], ankle_roll=LIM["ankle_roll"][0])},
    # Past 0.4 rad of waist yaw a hanging elbow meets the back of the pelvis cover: the elbows come forward first.
    "twist_l": {**HOME, **both(shoulder_pitch=-0.9, elbow=-1.2), "waist_yaw": LIM["waist_yaw"][1], "head_pan": LIM["head_pan"][1]},
    "twist_r": {**HOME, **both(shoulder_pitch=-0.9, elbow=-1.2), "waist_yaw": LIM["waist_yaw"][0], "head_pan": LIM["head_pan"][0]},
    "twist_arms_down": {**HOME, "waist_yaw": 0.4},
    "look_down": {**HOME, "head_tilt": LIM["head_tilt"][1]},
    "look_up": {**HOME, "head_tilt": LIM["head_tilt"][0]},
    "pan_down": {**HOME, "head_pan": LIM["head_pan"][1], "head_tilt": LIM["head_tilt"][1]},
    "arms_up": {**both(shoulder_pitch=LIM["shoulder_pitch"][0], elbow=-0.3)},
    "arms_out": {**both(shoulder_roll=LIM["shoulder_roll"][1], elbow=LIM["elbow"][0], upper_arm_yaw=LIM["upper_arm_yaw"][1])},
    "arms_in": {**both(shoulder_roll=LIM["shoulder_roll"][0], shoulder_pitch=-0.6, elbow=LIM["elbow"][0], wrist_pitch=1.2)},
    "arms_back": {**both(shoulder_pitch=LIM["shoulder_pitch"][1], elbow=-0.4)},
}


def _rot(axis, ang):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    x, y, z = a
    c, s = math.cos(ang), math.sin(ang)
    C = 1 - c
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def link_transforms(pose: dict, js: list[Joint] | None = None) -> dict[str, np.ndarray]:
    """4x4 world transforms (mm) of every link for a pose. The pelvis stays at the origin."""
    js = js or joints()
    T = {ROOT: np.eye(4)}
    pending = list(js)
    while pending:
        progress = False
        for j in list(pending):
            if j.parent not in T:
                continue
            q = pose.get(j.name, 0.0)
            local = np.eye(4)
            if j.kind == "slide":
                local[:3, 3] = np.asarray(j.axis, float) * q * 1000.0
            else:
                R = _rot(j.axis, q)
                a = np.asarray(j.anchor, float)
                local[:3, :3] = R
                local[:3, 3] = a - R @ a
            T[j.child] = T[j.parent] @ local
            pending.remove(j)
            progress = True
        if not progress:
            raise ValueError(f"joint tree is broken at {[j.name for j in pending]}")
    return T


def sole_points(pose: dict, js=None):
    """Both feet's outline corners in the pelvis frame for a pose: {'l': [xyz...], 'r': [...]}."""
    T = link_transforms(pose, js)
    out = {}
    for s in ("l", "r"):
        M = T[f"{s}_foot"]
        out[s] = [(M @ np.array([*p, 1.0]))[:3] for p in leg.sole_corners(s)]
    return out

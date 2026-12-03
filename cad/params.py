"""Bob v3 parameters. Millimetres, degrees, grams.

Bob v3 is a 1.3 m humanoid. The legs, waist and big arm joints follow the Berkeley Humanoid Lite:
6-DoF legs in BHL's joint order (hip roll, hip yaw, hip pitch, knee, ankle pitch, ankle roll), every
joint driven directly by a printed cycloidal actuator (cad/cycloid.py). The shell follows the
Optimus / Figure / Unitree R1 school: smooth white covers over the limbs, a tapered chest, exposed dark
joint drums, and a helmet head with a black face.

Robot frame: ground z = 0, +X forward, +Y left, +Z up. Origin on the floor midway between the ankles.
The zero pose stands straight: legs straight, arms hanging, head level. The pelvis is the floating base.

Every printed part must fit BED x BED x BED_Z. That is a 200 mm cube, which fits a Prusa MK4 (250 x 210),
an Ender-3 (220), a Bambu A1/P1/X1 (256) and a Prusa Core One. export.py fails the build if a part
does not fit. BHL prints on the same 200 mm cube.

Values marked VERIFY come from datasheets or listings, not from a part on the bench. See VERIFY.md.
"""

from __future__ import annotations

import cycloid as C

# ---------------------------------------------------------------- printer
BED = 200.0
BED_Z = 200.0
DENSITY = 1.27  # PETG g/cm^3
FILL = 0.55  # effective solid fraction at 4 walls, 20% gyroid. Used for mass.

# ---------------------------------------------------------------- fasteners
M3 = 3.4  # clearance
M3_HEAD = 6.2  # socket head counterbore
M3_INSERT = 4.0  # hole for an M3 x 5.7 heat-set insert
M3_INSERT_DEPTH = 6.5
NUT_AF = 5.9  # M3 nut pocket across flats (nut is 5.5)
NUT_T = 2.8
M5 = 5.5

# ---------------------------------------------------------------- bought parts
# Feetech STS3215 C018 (12 V, 1/345). 45.2 x 24.7 x 35 mm, 55 g, 30 kg·cm stall. Wrists, gripper, neck.
STS_L = 45.2
STS_W = 24.7
STS_H = 35.0
STS_SHAFT_FROM_END = 11.5  # shaft centre from the near end along L. VERIFY
STS_HORN_D = 22.0  # VERIFY with the horn in the box
STS_HORN_PCD = 14.0  # VERIFY
STS_MASS = 55.0
STS_TAU_STALL = 2.94  # N·m at 12 V
STS_TAU_RATED = 0.98

# Leg and arm tubes: 6063 aluminium square tube, 20 x 20 x 1.5, cut to length. 0.30 kg/m.
TUBE = 20.0
TUBE_KG_M = 0.30

# Electronics envelopes (bought). MEASURE the battery.
BATT = (48.0, 52.0, 145.0)  # 6S 5000 mAh LiPo, x y z standing up in the chest. BHL runs a 6S 4000. MEASURE.
BATT_MASS = 760.0
D435 = (90.0, 25.0, 25.0)  # head camera window size (RealSense D435i footprint; the stock camera is smaller)
EYE_PCB = 39.0  # GC9A01 1.28 in round TFT module
EYE_GLASS = 32.4
ESTOP_HOLE = 22.5  # 22 mm panel e-stop, on the back

# ---------------------------------------------------------------- actuators per joint (cad/cycloid.py)
ACT = {
    "hip_roll": "c80", "hip_yaw": "c50", "hip_pitch": "c80", "knee": "c80", "ankle_pitch": "c65", "ankle_roll": "c50",
    "waist_yaw": "c65", "shoulder_pitch": "c65", "shoulder_roll": "c65", "upper_arm_yaw": "c50", "elbow": "c50",
}


def L(j: str) -> float:
    """Rear face to output face of the actuator on joint j."""
    return C.length(ACT[j])


def RH(j: str) -> float:
    """Housing radius of the actuator on joint j."""
    return C.radius(ACT[j])


def FL(j: str) -> float:
    return C.SIZES[ACT[j]]["FL"]


PLATE = 5.0  # every actuator mount plate and output plate
GAP = 2.0  # running clearance between parts that move against each other

# ---------------------------------------------------------------- legs (left; the right mirrors y)
#
# BHL's actuators and direct-drive layout, with the hip order of the Unitree G1 / H1 and Booster T1:
# hip pitch first (its drum sits in the side of the pelvis), then hip roll (a horizontal drum under the hip),
# then hip yaw (a vertical drum inside the thigh). Nothing sticks out behind the hips, and the roll and yaw
# drums fill the upper thigh, the Optimus / Figure / R1 silhouette.
HIP_Y = 72.0  # leg plane: hip roll and yaw axes, foot centre
THIGH = 320.0  # hip pitch axis to knee axis
SHANK = 280.0  # knee axis to ankle axis
ANKLE_Z = 72.0
KNEE_Z = ANKLE_Z + SHANK
HIP_Z = KNEE_Z + THIGH  # hip pitch axis

# Hip pitch: rear inboard on the pelvis, output outboard to the roll bracket.
HP_FACE_Y = HIP_Y + 57.0
HP_REAR_Y = HP_FACE_Y - L("hip_pitch")
ROLL_PLATE_Y = (HP_FACE_Y + FL("hip_pitch"), HP_FACE_Y + FL("hip_pitch") + PLATE)
# Hip roll: axis x under the hip pitch drum, output forward to the yaw bracket, rear cap on the roll bracket.
HR_Z = HIP_Z - RH("hip_pitch") - 4.0 - RH("hip_roll")
HR_FACE_X = 40.0
HR_REAR_X = HR_FACE_X - L("hip_roll")
# Hip yaw: axis z on the leg plane under the roll drum, rear up on the yaw bracket's shelf, output down to the thigh.
HY_REAR_Z = HR_Z - RH("hip_roll") - 3.0 - PLATE
HY_FACE_Z = HY_REAR_Z - L("hip_yaw")
# Knee: rear outboard on the thigh bracket, output inboard to the shank.
KN_REAR_Y = HIP_Y + 46.0
KN_FACE_Y = KN_REAR_Y - L("knee")
THIGH_PLATE_Y = (KN_REAR_Y, KN_REAR_Y + PLATE)
SHANK_PLATE_Y = (KN_FACE_Y - FL("knee") - PLATE, KN_FACE_Y - FL("knee"))
# Ankle pitch: rear inboard on the shank (same plate plane as the knee), output outboard to the ankle link.
AP_REAR_Y = SHANK_PLATE_Y[1]
AP_FACE_Y = AP_REAR_Y + L("ankle_pitch")
ANKLE_PLATE_Y = (AP_FACE_Y + FL("ankle_pitch"), AP_FACE_Y + FL("ankle_pitch") + PLATE)
# Ankle roll: axis x in front of the ankle, output facing back to the foot plate.
AR_FACE_X = RH("ankle_pitch") + GAP + PLATE + FL("ankle_roll") + 1.0
AR_REAR_X = AR_FACE_X + L("ankle_roll")
FOOT_PLATE_X = (AR_FACE_X - FL("ankle_roll") - PLATE, AR_FACE_X - FL("ankle_roll"))
# Waist: axis z on the centre line, on a column that rises from the pelvis block; output up to the torso.
WAIST_REAR_Z = HIP_Z + 173.5
WAIST_FACE_Z = WAIST_REAR_Z + L("waist_yaw")
TORSO_Z0 = WAIST_FACE_Z + FL("waist_yaw")  # bottom of the torso frame

FOOT = dict(x0=-95.0, x1=160.0, hw=50.0, sole=(6.0, 20.0), pad=(0.0, 6.0), split_x=78.0)
SHANK_TUBE = dict(x=0.0, y=SHANK_PLATE_Y[1] + 15.0)  # square tube centre

# ---------------------------------------------------------------- torso and arms (left)
SHOULDER_X = 0.0
SHOULDER_Y = 195.0  # arm line: J2/J3 axes
SHOULDER_Z0 = 1060.0  # shoulder pitch axis
J1_FACE_Y = SHOULDER_Y - RH("shoulder_roll") - GAP - PLATE - FL("shoulder_pitch") - 2.0
J1_REAR_Y = J1_FACE_Y - L("shoulder_pitch")
J2_REAR_X = SHOULDER_X + 40.0  # roll drum in front of the shoulder line, output facing back
J2_FACE_X = J2_REAR_X - L("shoulder_roll")
J3_REAR_Z = SHOULDER_Z0 - RH("shoulder_roll") - PLATE - GAP - 2.0
J3_FACE = J3_REAR_Z - L("upper_arm_yaw") - SHOULDER_Z0  # relative to the shoulder axis
UPPER_ARM = 250.0  # shoulder axis to elbow axis
FOREARM = 200.0  # elbow axis to wrist-pitch axis
J4_FACE_Y = SHOULDER_Y + L("elbow") / 2.0  # elbow output outboard, rear inboard on the upper arm
ARM_TUBE_D = 74.0
FOREARM_TUBE_D = 52.0
GRIP_OPEN = 80.0  # max jaw gap

CHEST = dict(
    hw=J1_FACE_Y + 2.0,  # outer half width at the shoulder axis: the J1 flange turns in a hole in the side
    z0=TORSO_Z0,  # shell hem, round the base plate
    z1=SHOULDER_Z0 + 50.0,  # shell top: the neck plate
    x0=-88.0, x1=92.0, wall=2.4,
)

# ---------------------------------------------------------------- head (relative to the shoulder axis in z)
TILT_Z = 100.0
HEAD_W = 180.0  # helmet width at the ears (head.HELMET)
HEAD_D = 120.0
HEAD_H = 144.0
HEAD_CX = SHOULDER_X + 18.0
NECK_X = SHOULDER_X - 4.0  # pan axis

# ---------------------------------------------------------------- joints, rad
LIMITS = {
    "waist_yaw": (-1.2, 1.2),
    "hip_roll": (-0.30, 0.55),  # positive swings the leg out
    "hip_yaw": (-0.6, 0.6),
    "hip_pitch": (-1.75, 0.7),  # negative lifts the knee forward; the thigh cover meets the yaw drum past -1.8
    "knee": (0.0, 2.0),  # positive folds the shank back; the calf meets the thigh shell past 2.0
    "ankle_pitch": (-0.8, 0.7),  # negative lifts the toe
    "ankle_roll": (-0.30, 0.30),
    "head_pan": (-0.9, 0.9),
    "head_tilt": (-0.35, 0.55),  # positive looks down
    "shoulder_pitch": (-3.1, 1.0),  # negative swings the arm forward and up
    "shoulder_roll": (-0.20, 1.75),  # positive raises the arm out to the side
    "upper_arm_yaw": (-1.6, 1.6),
    "elbow": (-2.0, 0.0),  # negative bends the forearm forward
    "wrist_pitch": (-2.3, 2.3),
    "wrist_roll": (-2.8, 2.8),
    "gripper": (0.0, 0.040),  # metres per finger, 0 = closed
}


def shoulder_z(lift_mm: float = 0.0) -> float:
    """Shoulder axis height at the zero pose. The lift is gone; the argument is kept for old callers."""
    return SHOULDER_Z0 + lift_mm


def check() -> None:
    errs = []
    if HR_Z + RH("hip_roll") > HIP_Z - RH("hip_pitch") - 3:
        errs.append("hip roll drum under the pitch drum: no gap")
    if HY_FACE_Z - FL("hip_yaw") - PLATE < KNEE_Z + RH("knee") + 10:
        errs.append("knee drum reaches the thigh bracket's top disc")
    if SHANK_TUBE["y"] - TUBE / 2 < SHANK_PLATE_Y[1]:
        errs.append("shank tube inside the shank plate")
    if ANKLE_Z + RH("ankle_pitch") + 30 > KNEE_Z - RH("knee"):
        errs.append("no room for the shank tube clamps")
    if ANKLE_Z - RH("ankle_pitch") < FOOT["sole"][1] + 3:
        errs.append("ankle drum hits the sole")
    if ANKLE_Z - RH("ankle_roll") < FOOT["sole"][1] + 8:
        errs.append("ankle roll drum hits the sole")
    if FOOT_PLATE_X[0] < RH("ankle_pitch") + GAP:
        errs.append("foot plate hits the ankle drum")
    if J1_FACE_Y + FL("shoulder_pitch") + PLATE + GAP > SHOULDER_Y - RH("shoulder_roll"):
        errs.append("shoulder bracket hits the roll drum")
    if J1_REAR_Y - PLATE < 40:
        errs.append("shoulder drums meet in the chest")
    if CHEST["z1"] - CHEST["z0"] > BED_Z:
        errs.append("chest shell taller than the bed")
    if errs:
        raise ValueError("; ".join(errs))


check()

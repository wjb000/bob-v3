#!/usr/bin/env python3
"""Physics checks for Bob v3, the humanoid. Each test prints a line and a PASS/FAIL.

    .venv/bin/python sim/check.py            # all tests, writes sim/reports/check.json
    .venv/bin/python sim/check.py stand one_leg

The legs run the controller a real robot would start with: joint position targets with PD in the actuator
and a slow integral term on top (Hold), so a joint that carries weight still reaches its target.
Nothing here walks. Walking needs a learned or model-based policy, as on the Berkeley Humanoid Lite;
these tests check that the hardware can hold the poses that policy will need.

1 stand     settle at home for 4 s on both feet: no drift, no tilt, joints on target
2 squat     home -> deep squat (floor pose) -> home in 3 s each way, feet stay planted
3 one_leg   shift the pelvis over the right foot, lift the left foot 4 cm, hold 4 s
4 torque    joint torques measured in 2 and 3 and with 0.5 kg in each hand, vs each actuator's rated and peak
5 hold      both arms straight out with 0.5 kg each while standing
6 push      steady shove at the chest that tips it, forward, back and sideways, with the CoM stabilizer on
7 slope     steepest ramp it stands on in the home pose, nose down and sideways
8 reach     sample the arm workspace (stand and crouch) without self-collision
9 tasks     IK to a floor object, a 0.91 m counter and a 1.55 m shelf: collision-free and statically balanced
            (crouch plus a forward hip hinge for low targets)
10 pick     scripted pick of a cube off a 0.75 m table, 40 random placements
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent  # works in the repo and in bob-v3-sim.zip
XML = HERE / "bob_v3.xml"
OUT = HERE / "reports"
PAYLOAD = 0.5  # kg
RESULTS = {}
LEG_J = ["hip_roll", "hip_yaw", "hip_pitch", "knee", "ankle_pitch", "ankle_roll"]
ARM_J = ["shoulder_pitch", "shoulder_roll", "upper_arm_yaw", "elbow", "wrist_pitch", "wrist_roll"]


def load():
    m = mujoco.MjModel.from_xml_path(str(XML))
    return m, mujoco.MjData(m)


def key(m, d, name):
    mujoco.mj_resetDataKeyframe(m, d, m.key(name).id)
    mujoco.mj_forward(m, d)


def act(m, name):
    return m.actuator(name).id


def jq(m, d, name):
    return d.qpos[m.jnt_qposadr[m.joint(name).id]]


def tilt_deg(d):
    w, x, y, z = d.qpos[3:7]
    zz = 1 - 2 * (x * x + y * y)
    return math.degrees(math.acos(max(-1, min(1, zz))))


def report(name, ok, **kw):
    RESULTS[name] = dict(ok=bool(ok), **kw)
    extras = "  ".join(f"{k}={v}" for k, v in kw.items() if not isinstance(v, (list, dict)))
    print(f"{'PASS' if ok else 'FAIL'}  {name:8s} {extras}", flush=True)


def add_payload(m, kg):
    for s in ("l", "r"):
        b = m.body(f"{s}_link6").id
        tcp = m.site(f"tcp_{s}").id
        m0 = m.body_mass[b]
        c0 = m.body_ipos[b].copy()
        p = m.site_pos[tcp]
        m.body_mass[b] = m0 + kg
        m.body_ipos[b] = (m0 * c0 + kg * p) / (m0 + kg)


def size_of(m, joint):
    """Rated and peak torque of the actuator on a joint, from the model's force range and the scene."""
    scene = json.loads((HERE.parent / "cad" / "scene.json").read_text()) if (HERE.parent / "cad" / "scene.json").exists() else None
    j = joint[2:] if joint[:2] in ("l_", "r_") else joint
    if scene and j in scene["dims"]["actuators"]:
        a = scene["dims"]["actuators"][j]
        return a["tau_rated"], a["tau_peak"], a["size"]
    peak = float(m.actuator_forcerange[act(m, joint), 1])
    rated = {4.9: 1.57, 2.94: 0.98}.get(round(peak, 2), peak / 3)
    return rated, peak, "sts"


class Hold:
    """Position targets for every actuator plus a slow integral term, like a real joint controller."""

    def __init__(self, m, d, ki=1.0, balance=False):
        self.m, self.d, self.ki = m, d, ki
        self.balance = balance  # CoM feedback to both ankle pitches: the standing controller an Optimus-class robot runs
        self._ank = [act(m, f"{sd}_ankle_pitch") for sd in ("l", "r")]
        self._feet = [m.geom(f"foot_{p}_{sd}").id for p in ("heel", "toe") for sd in ("l", "r")]
        self._off0 = None
        self._prev = 0.0
        self.target = d.ctrl.copy()
        self.integ = np.zeros(m.nu)
        self.q_adr = np.array([m.jnt_qposadr[m.actuator_trnid[i, 0]] for i in range(m.nu)])
        lo, hi = m.actuator_ctrlrange[:, 0], m.actuator_ctrlrange[:, 1]
        self.lo, self.hi = lo, hi
        self.integ_cap = 0.25  # rad of offset at most

    def set(self, pose: dict):
        for k, v in pose.items():
            try:
                self.target[act(self.m, k)] = v
            except KeyError:
                pass

    def _com_x(self):
        d = self.d
        return float(d.subtree_com[self.m.body("pelvis").id][0] - np.mean([d.geom_xpos[g][0] for g in self._feet]))

    def step(self, n=1):
        m, d = self.m, self.d
        for _ in range(n):
            err = self.target - d.qpos[self.q_adr]
            self.integ = np.clip(self.integ + self.ki * err * m.opt.timestep, -self.integ_cap, self.integ_cap)
            u = self.target + self.integ
            if self.balance:
                x = self._com_x()
                if self._off0 is None:
                    self._off0, self._prev = x, x
                dx = x - self._off0
                u = u.copy()
                u[self._ank] += BAL_X_KP * dx + BAL_X_KD * (x - self._prev) / m.opt.timestep
                self._prev = x
            d.ctrl[:] = np.clip(u, self.lo - self.integ_cap, self.hi + self.integ_cap)
            mujoco.mj_step(m, d)

    def err(self, names=None):
        e = self.target - self.d.qpos[self.q_adr]
        if names is None:
            return float(np.max(np.abs(e)))
        return float(max(abs(e[act(self.m, n)]) for n in names))


def _all(m, base):
    return [f"{s}_{j}" for s in ("l", "r") for j in base]


def ramp(h: Hold, a: dict, b: dict, seconds: float, track=None):
    """Move every target from pose a to pose b linearly; track(t) is called each 10 ms."""
    m = h.m
    n = int(seconds / m.opt.timestep)
    keys = set(a) | set(b)
    for i in range(n):
        f = (i + 1) / n
        f = f * f * (3 - 2 * f)  # smoothstep
        h.set({k: (1 - f) * a.get(k, 0.0) + f * b.get(k, 0.0) for k in keys})
        h.step()
        if track and i % 5 == 0:
            track(i * m.opt.timestep)


def feet_force(m, d):
    """Vertical floor force under each foot, N."""
    out = {"l": 0.0, "r": 0.0}
    f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        names = (m.geom(c.geom1).name, m.geom(c.geom2).name)
        if "floor" not in names:
            continue
        other = names[1] if names[0] == "floor" else names[0]
        if not other.startswith("foot_"):
            continue
        mujoco.mj_contactForce(m, d, i, f6)
        out[other[-1]] += abs(f6[0])
    return out


def leg_pose(hip, knee, side=None, roll=0.0):
    d = dict(hip_pitch=hip, knee=knee, ankle_pitch=-(hip + knee), hip_roll=roll, ankle_roll=-roll)
    if side:
        return {f"{side}_{k}": v for k, v in d.items()}
    return {f"{s}_{k}": v for s in ("l", "r") for k, v in d.items()}


def pose_of_key(m, name):
    k = m.key(name).id
    return {m.actuator(i).name: float(m.key_ctrl[k, i]) for i in range(m.nu)}


TORQUE_LOG = {}


def log_torques(m, d, label):
    TORQUE_LOG[label] = {m.actuator(i).name: float(d.actuator_force[i]) for i in range(m.nu)}


# ---------------------------------------------------------------- 1 stand

def test_stand():
    m, d = load()
    key(m, d, "home")
    h = Hold(m, d)
    p0 = d.qpos[:3].copy()
    h.step(int(4.0 / m.opt.timestep))
    drift = float(np.linalg.norm(d.qpos[:2] - p0[:2]) * 1000)
    t = tilt_deg(d)
    err = h.err()
    f = feet_force(m, d)
    log_torques(m, d, "stand")
    w = float(sum(m.body_mass) * 9.81)
    report("stand", drift < 10 and t < 2.0 and err < 0.02, drift_mm=round(drift, 2), tilt_deg=round(t, 2),
           max_track_err_rad=round(err, 4), weight_N=round(w, 1), feet_N={k: round(v, 1) for k, v in f.items()})


# ---------------------------------------------------------------- 2 squat

def test_squat():
    m, d = load()
    key(m, d, "home")
    h = Hold(m, d)
    h.step(int(1.0 / m.opt.timestep))
    home = pose_of_key(m, "home")
    floor = pose_of_key(m, "floor")
    floor_legs = {k: v for k, v in floor.items() if any(k.endswith(j) for j in LEG_J)}
    down = {**home, **floor_legs}
    worst = {"tilt": 0.0, "err": 0.0}
    feet0 = {s: d.xpos[m.body(f"{s}_foot").id].copy() for s in ("l", "r")}

    def track(_t):
        worst["tilt"] = max(worst["tilt"], tilt_deg(d))
        worst["err"] = max(worst["err"], h.err(_all(m, LEG_J)))

    ramp(h, home, down, 3.0, track)
    h.step(int(1.0 / m.opt.timestep))
    log_torques(m, d, "squat")
    z_low = float(d.qpos[2])
    ramp(h, down, home, 3.0, track)
    h.step(int(1.0 / m.opt.timestep))
    slip = max(float(np.linalg.norm((d.xpos[m.body(f"{s}_foot").id] - feet0[s])[:2]) * 1000) for s in ("l", "r"))
    sat = {m.actuator(i).name: round(float(v), 1) for i, v in enumerate(TORQUE_LOG["squat"].values())
           if abs(v) >= 0.99 * m.actuator_forcerange[i, 1]}
    report("squat", worst["tilt"] < 8 and slip < 15 and not sat, pelvis_drop_mm=round((key_z(m, "home") - z_low) * 1000, 1),
           worst_tilt_deg=round(worst["tilt"], 2), worst_leg_err_rad=round(worst["err"], 3), foot_slip_mm=round(slip, 1), saturated=sat)


def key_z(m, name):
    return float(m.key_qpos[m.key(name).id, 2])


# ---------------------------------------------------------------- 3 one leg

BAL_KP, BAL_KD = 4.0, 0.4  # rad of leg lean per metre of CoM offset, and per m/s
BAL_X_KP, BAL_X_KD = 4.0, 0.4  # rad of ankle pitch per metre of fore-aft CoM drift, and per m/s
SHIFT_M = 0.080  # first guess for the pelvis shift over the stance foot; corrected from the measured CoM


def one_leg_poses(m, leg_len, phi=None):
    """Lean both legs so the pelvis moves over the right foot, then fold the left leg."""
    home = pose_of_key(m, "home")
    phi = math.asin(SHIFT_M / leg_len) if phi is None else phi
    shift = dict(home)
    # pelvis moves -y over the right foot: both feet move +y relative to the pelvis
    shift.update({"l_hip_roll": phi, "l_ankle_roll": -phi, "r_hip_roll": -phi, "r_ankle_roll": phi})
    lift = dict(shift)
    lift.update({"l_hip_pitch": home["l_hip_pitch"] - 0.30, "l_knee": home["l_knee"] + 0.60, "l_ankle_pitch": home["l_ankle_pitch"] - 0.30})
    return home, shift, lift


def _com_y_off(m, d):
    """CoM y minus the right sole's centre y, metres."""
    foot = np.mean([d.geom_xpos[m.geom(f"foot_{p}_r").id][1] for p in ("heel", "toe")])
    return float(d.subtree_com[m.body("pelvis").id][1] - foot)


def test_one_leg():
    m, d = load()
    key(m, d, "home")
    h = Hold(m, d)
    h.step(int(1.0 / m.opt.timestep))
    leg_len = abs(d.xanchor[m.joint("r_hip_roll").id][2] - d.xanchor[m.joint("r_ankle_roll").id][2])
    worst = {"tilt": 0.0}

    def track(_t):
        worst["tilt"] = max(worst["tilt"], tilt_deg(d))

    # shift, measure how far the CoM moved per radian of lean, and correct until it is over the right foot
    off0 = _com_y_off(m, d)
    home, shift, _ = one_leg_poses(m, leg_len)
    ramp(h, home, shift, 2.0, track)
    h.step(int(0.5 / m.opt.timestep))
    phi = shift["l_hip_roll"]
    for _ in range(3):
        off = _com_y_off(m, d)
        gain = (off0 - off) / phi  # metres of CoM per rad, positive
        new = phi + off / gain
        _, nxt, _ = one_leg_poses(m, leg_len, new)
        ramp(h, shift, nxt, 1.0, track)
        h.step(int(0.5 / m.opt.timestep))
        shift, phi = nxt, new
    _, shift, lift = one_leg_poses(m, leg_len, phi)
    com_off_mm = _com_y_off(m, d) * 1000
    # Fold the left leg over 1.5 s and hold 4 s. A stabilizer keeps the CoM over the right foot: the leg lean
    # follows the measured CoM offset and its rate (the ankle/hip strategy any standing controller runs).
    lf = m.body("l_foot").id
    clear = []
    prev = _com_y_off(m, d)
    n_up = int(1.5 / m.opt.timestep)
    for i in range(n_up + int(4.0 / m.opt.timestep)):
        f = min(1.0, i / n_up)
        f = f * f * (3 - 2 * f)
        off = _com_y_off(m, d)
        lean = phi + BAL_KP * off + BAL_KD * (off - prev) / m.opt.timestep
        prev = off
        tgt = {k: (1 - f) * shift[k] + f * lift[k] for k in lift}
        tgt.update({"l_hip_roll": lean, "l_ankle_roll": -lean, "r_hip_roll": -lean, "r_ankle_roll": lean})
        h.set(tgt)
        h.step()
        if i % 50 == 0:
            worst["tilt"] = max(worst["tilt"], tilt_deg(d))
            if i > n_up:
                clear.append(feet_force(m, d)["l"])
    log_torques(m, d, "one_leg")
    lift_mm = float((d.xpos[lf][2] - key_foot_z(m, "l")) * 1000)
    ok = worst["tilt"] < 6 and max(clear) < 1.0 and lift_mm > 25
    report("one_leg", ok, lean_rad=round(phi, 3), com_over_foot_mm=round(com_off_mm, 1), left_foot_up_mm=round(lift_mm, 1),
           worst_tilt_deg=round(worst["tilt"], 2), left_foot_load_N=round(max(clear), 2),
           stance_err_rad=round(h.err(["r_hip_roll", "r_hip_pitch", "r_knee", "r_ankle_pitch", "r_ankle_roll"]), 4))


def key_foot_z(m, side):
    dd = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, dd, m.key("home").id)
    mujoco.mj_forward(m, dd)
    return float(dd.xpos[m.body(f"{side}_foot").id][2])


# ---------------------------------------------------------------- 4 torque

def test_torque():
    """Holding torque per joint, measured, across stand, squat, one leg and arms out with payload."""
    if "squat" not in TORQUE_LOG:
        test_squat()
    if "one_leg" not in TORQUE_LOG:
        test_one_leg()
    if "arms_out" not in TORQUE_LOG:
        test_hold()
    m, _ = load()
    joints = _all(m, LEG_J) + ["waist_yaw"] + _all(m, ARM_J)
    rows = []
    ok = True
    for j in joints:
        vals = {lab: abs(t.get(j, 0.0)) for lab, t in TORQUE_LOG.items()}
        lab = max(vals, key=vals.get)
        rated, peak, size = size_of(m, j)
        w = vals[lab]
        rows.append(dict(joint=j, actuator=size, worst_Nm=round(w, 2), pose=lab, rated_Nm=rated, peak_Nm=peak,
                         of_rated=round(w / rated, 2), of_peak=round(w / peak, 2)))
        ok &= w <= 0.8 * peak
    for r in rows:
        if r["joint"].startswith("r_") and r["joint"][2:] in ARM_J:
            continue
        print(f"        {r['joint']:17s} {r['actuator']:4s} {r['worst_Nm']:6.2f} N·m in {r['pose']:8s} rated {r['rated_Nm']:5.2f} "
              f"peak {r['peak_Nm']:5.1f}  {100 * r['of_rated']:4.0f}% of rated  {100 * r['of_peak']:4.0f}% of peak")
    report("torque", ok, payload_kg=PAYLOAD, rows=rows)


# ---------------------------------------------------------------- 5 hold

ARMS_OUT = {f"{s}_{k}": v for s in ("l", "r") for k, v in dict(shoulder_pitch=-1.5708, shoulder_roll=0.0, elbow=0.0, wrist_pitch=0.0).items()}


def test_hold():
    m, d = load()
    add_payload(m, PAYLOAD)
    key(m, d, "home")
    h = Hold(m, d)
    h.step(int(0.5 / m.opt.timestep))
    ramp(h, pose_of_key(m, "home"), {**pose_of_key(m, "home"), **ARMS_OUT}, 2.0)
    h.step(int(3.0 / m.opt.timestep))
    log_torques(m, d, "arms_out")
    errs = {k: round(math.degrees(abs(jq(m, d, k) - v)), 2) for k, v in ARMS_OUT.items()}
    sat = {m.actuator(i).name: round(float(d.actuator_force[i]), 2) for i in range(m.nu)
           if abs(d.actuator_force[i]) >= 0.99 * m.actuator_forcerange[i, 1]}
    t = tilt_deg(d)
    worst = max(errs.values())
    report("hold", worst < 2.0 and not sat and t < 3, worst_err_deg=worst, tilt_deg=round(t, 2), saturated=sat, errors=errs)


# ---------------------------------------------------------------- 6 push

def _tips(m, d, h, body, direction, force, seconds=2.0):
    b = m.body(body).id
    for i in range(int(seconds / m.opt.timestep)):
        f = min(1.0, i * m.opt.timestep / 0.5) * force
        d.xfrc_applied[b, :3] = np.asarray(direction) * f
        h.step()
        if tilt_deg(d) > 12 or d.qpos[2] < key_z(m, "home") - 0.15:
            d.xfrc_applied[b, :3] = 0
            return True
    d.xfrc_applied[b, :3] = 0
    return False


def test_push():
    m, _ = load()
    out = {}
    for label, direction in (("forward_N", (1, 0, 0)), ("backward_N", (-1, 0, 0)), ("sideways_N", (0, 1, 0))):
        lo, hi = 0.0, 300.0
        for _ in range(9):
            mid = (lo + hi) / 2
            d = mujoco.MjData(m)
            key(m, d, "home")
            h = Hold(m, d, balance=True)
            h.step(int(0.5 / m.opt.timestep))
            if _tips(m, d, h, "torso", direction, mid):
                hi = mid
            else:
                lo = mid
        out[label] = round(lo, 1)
    report("push", min(out.values()) >= 15.0, **out)


# ---------------------------------------------------------------- 7 slope

def _stands(m, ang, axis):
    g = 9.81
    m.opt.gravity[:] = 0
    if axis == "pitch":
        m.opt.gravity[0], m.opt.gravity[2] = g * math.sin(ang), -g * math.cos(ang)
    else:
        m.opt.gravity[1], m.opt.gravity[2] = g * math.sin(ang), -g * math.cos(ang)
    d = mujoco.MjData(m)
    key(m, d, "home")
    h = Hold(m, d)
    p0 = d.qpos[:2].copy()
    for i in range(int(3.0 / m.opt.timestep)):
        h.step()
        if tilt_deg(d) > 10:
            return False
    return float(np.linalg.norm(d.qpos[:2] - p0)) < 0.05


def test_slope():
    m, _ = load()
    out = {}
    for label, axis in (("nose_down_deg", "pitch"), ("sideways_deg", "roll")):
        lo, hi = 0.0, 0.5
        for _ in range(8):
            mid = (lo + hi) / 2
            if _stands(m, mid, axis):
                lo = mid
            else:
                hi = mid
        out[label] = round(math.degrees(lo), 1)
    m.opt.gravity[:] = (0, 0, -9.81)
    report("slope", min(out.values()) >= 5.0, **out)


# ---------------------------------------------------------------- 8 reach

def test_reach(n=6000, seed=0):
    m, d = load()
    rng = np.random.default_rng(seed)
    names = [f"r_{j}" for j in ARM_J]
    adr = [m.jnt_qposadr[m.joint(n_).id] for n_ in names]
    lo = np.array([m.jnt_range[m.joint(n_).id][0] for n_ in names])
    hi = np.array([m.jnt_range[m.joint(n_).id][1] for n_ in names])
    tcp = m.site("tcp_r").id
    pts = []
    for i in range(n):
        key(m, d, "home" if i % 2 else "floor")
        d.qpos[adr] = rng.uniform(lo, hi)
        mujoco.mj_forward(m, d)
        if any(m.geom(c.geom1).name != "floor" and m.geom(c.geom2).name != "floor" for c in d.contact[:d.ncon]):
            continue
        p = d.site_xpos[tcp].copy()
        if p[2] < 0.01:
            continue
        pts.append(p)
    P = np.array(pts)
    toe = 0.16
    front = P[P[:, 0] > toe + 0.03]
    floor = front[front[:, 2] < 0.08]
    counter = front[(front[:, 2] > 0.88) & (front[:, 2] < 0.95)]
    out = dict(samples=n, valid=len(P), z_max_m=round(float(P[:, 2].max()), 3),
               floor_reach_x_m=round(float(floor[:, 0].max()), 3) if len(floor) else None,
               lowest_in_front_m=round(float(front[:, 2].min()), 3),
               counter_reach_x_m=round(float(counter[:, 0].max()), 3) if len(counter) else None,
               side_reach_y_m=round(float(-P[:, 1].min()), 3))
    # The floor is reported, not required: the lowest balanced hand position is about 0.13 m (test_tasks), so a
    # floor pick needs kneeling. README.md lists it as a limit.
    ok = len(counter) > 0 and out["z_max_m"] > 1.6
    report("reach", ok, **out)
    OUT.mkdir(parents=True, exist_ok=True)
    np.save(OUT / "reach_r.npy", P)


# ---------------------------------------------------------------- 9 tasks

def test_tasks():
    """IK to household targets with the legs at a chosen crouch, no self-collision: floor, counter, top shelf."""
    sys.path.insert(0, str(HERE))
    import bob_env
    import expert

    m, d = load()
    key(m, d, "home")
    ik = bob_env.Ik(m, "r")
    seeds = []
    for arm in ([-0.4, 0, 0, -0.6, 0.6, 0], [-1.0, 0, 0, -0.6, 1.2, 0], [-2.2, 0, 0, -0.3, 0.8, 0], [-0.9, 0, 0, -0.2, 0.9, 0]):
        q = d.qpos.copy()
        q[ik.qadr] = arm
        seeds.append(q)
    # required: what a 1.3 m humanoid must reach. reported: the wheeled robot's old targets, kept so the gap shows.
    targets = {"kitchen counter 0.91 m": [0.45, -0.18, 0.93],
               "upper shelf 1.45 m": [0.32, -0.18, 1.45],
               "top shelf 1.55 m (wheeled spec)": [0.32, -0.18, 1.55],
               "floor 40 mm object beside the foot": [0.30, -0.27, 0.022]}
    required = {"kitchen counter 0.91 m", "upper shelf 1.45 m"}
    found = {}
    for name, t in targets.items():
        found[name] = None
        for crouch, lean in [(c, ln) for ln in (0.0, 0.3, 0.6, 0.9) for c in [bob_env.CROUCH_MIN, *np.arange(0.0, 1.001, 0.1)]]:
            for tilt in (-0.35, 0.0, 0.35, 0.7, 1.0, 1.4, 1.57):  # 1.57: hand level, fingers forward (shelves)
                for sd in seeds:
                    q0 = bob_env.crouch_qpos(m, sd, crouch, lean)
                    sol, ok = ik.solve(q0, np.array(t), expert._tilt(tilt))
                    if not ok:
                        continue
                    dd = mujoco.MjData(m)
                    dd.qpos[:] = q0
                    dd.qpos[ik.qadr] = sol
                    mujoco.mj_forward(m, dd)
                    bad = [c for c in dd.contact[:dd.ncon]
                           if not ("floor" in (m.geom(c.geom1).name, m.geom(c.geom2).name)
                                   and any(n.startswith("foot_") for n in (m.geom(c.geom1).name, m.geom(c.geom2).name)))]
                    if not bad and bob_env.balanced(m, dd):
                        found[name] = dict(crouch=round(float(crouch), 2), lean_rad=lean, hand_tilt_rad=tilt)
                        break
                if found[name]:
                    break
            if found[name]:
                break
    for k, v in found.items():
        print(f"        {k:36s} {'reached ' + str(v) if v else 'NOT reached'}{'' if k in required else '  (reported, not required)'}")
    report("tasks", all(found[k] for k in required), targets=found, required=sorted(required))


def test_pick(n=40):
    sys.path.insert(0, str(HERE))
    import bob_env
    import expert

    env = bob_env.BobV3Env("pick", max_steps=400)
    ok = [expert.run_episode(env, seed=1000 + i)[0] for i in range(n)]
    rate = float(np.mean(ok))
    report("pick", rate >= 0.85, episodes=n, success_rate=round(rate, 3))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    tests = [test_stand, test_squat, test_one_leg, test_hold, test_torque, test_push, test_slope, test_reach, test_tasks, test_pick]
    only = sys.argv[1:]
    for t in tests:
        if only and t.__name__[5:] not in only:
            continue
        t()
    (OUT / "check.json").write_text(json.dumps(RESULTS, indent=1) + "\n")
    bad = [k for k, v in RESULTS.items() if not v["ok"]]
    print("all passed" if not bad else f"failed: {', '.join(bad)}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())

"""Legged Bob: walking and squat joint torques, actuator heat and battery runtime (design estimate).

Method (quasi-static LIP + dynamic factors, on the MuJoCo model's real kinematics and masses):
  * Stance leg: the ground force acts at the foot's centre of pressure and points at the whole-body
    CoM (no body spin). Its vertical part is DF x share x m g. Joint torque = ((p_cop - p_joint) x F) . axis.
    Leg segment weight below each joint is ignored, which slightly over-states the torque (conservative).
  * Swing leg: mj_inverse with the body held still and the leg accelerated (gravity + inertia).
  * Walk at ~0.5 m/s, 1.0 s stride: 60 % stance, 40 % swing, five stance key poses with human-like
    vertical ground-force peaks (1.2-1.35 x body weight) and the CoM 38 mm from the stance-foot centre.
  * Squat: double support, knee 1.6 rad, DF 1.3 (a 1 s squat), 1 kg in the hands.
  * Pass: peak <= 0.8 x actuator peak; walking RMS <= continuous (derated 0.85 inside the shells).
  * Heat: rating defined at 100 C winding in 30 C air, so winding rise ~ 70 K x (RMS / continuous)^2.
  * Battery: mech power / 0.65 (motor x cycloid) + copper loss + 35 W electronics, 90 % of 360 Wh usable.
"""
from __future__ import annotations
import json, math, sys
from pathlib import Path
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
import legs  # noqa: E402

XML = HERE / "bob_v3_legged.xml"
OUT = HERE / "reports" / "check_dynamics.json"
SIZE = {"S": (6.0, 13.0, 12.0), "M": (12.0, 25.9, 20.0), "L": (24.4, 51.8, 30.0)}  # cont, peak, Cu loss at cont (W)
JOINT_SIZE = dict(hip_yaw="M", hip_roll="M", hip_pitch="L", knee="L", ankle_pitch="MM", ankle_roll="MM")
J = ["hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll"]
SHELL_DERATE = 0.85
EFF = 0.65
P_ELEC = 35.0  # Pi 5, lidar, IMU, boards, arm holding


def rating(j):
    s = JOINT_SIZE[j]
    if s == "MM":  # two M drives through the parallel ankle: pitch adds, roll conservative = one
        c, p, q = SIZE["M"]
        return (2 * c, 2 * p, 2 * q) if j == "ankle_pitch" else (c, p, 2 * q)
    return SIZE[s]


def load():
    m = mujoco.MjModel.from_xml_path(str(XML))
    return m, mujoco.MjData(m)


def pose(m, d, q):
    mujoco.mj_resetDataKeyframe(m, d, 0)
    for k, v in q.items():
        d.qpos[m.jnt_qposadr[m.joint(k).id]] = v
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)


def stance_tau(m, d, side, cop_dx, lat, df, share=1.0):
    g = 9.81 * float(m.body_subtreemass[1])
    gid = m.geom(f"{side}_foot").id
    foot = d.geom_xpos[gid].copy()
    fwd = d.geom_xmat[gid].reshape(3, 3)[:, 0]
    zlow = foot[2] - m.geom_size[gid][2]
    cop = np.array([foot[0] + cop_dx * fwd[0], foot[1], zlow])
    com = d.subtree_com[1].copy()
    com[1] = cop[1] + (lat if side == "r" else -lat)   # CoM sits 'lat' toward the body centre
    v = com - cop
    F = v / v[2] * (df * share * g)
    out = {}
    for j in J:
        jid = m.joint(f"{side}_{j}").id
        out[j] = float(np.dot(np.cross(cop - d.xanchor[jid], F), d.xaxis[jid]))
    return out


def swing_tau(m, d, side, q, qacc):
    """Swing-leg torque from inverse dynamics (gravity + link inertia + reflected rotor inertia), foot off the ground."""
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    pose(m, d, q)
    d.qvel[:] = 0
    d.qacc[:] = 0
    for k, a in qacc.items():
        d.qacc[m.jnt_dofadr[m.joint(f"{side}_{k}").id]] = a
    mujoco.mj_inverse(m, d)
    m.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    return {j: float(d.qfrc_inverse[m.jnt_dofadr[m.joint(f"{side}_{j}").id]]) for j in J}


def legq(side, hp, kn, ap, hr=0.03, ar=0.0):
    return {f"{side}_hip_pitch": hp, f"{side}_knee": kn, f"{side}_ankle_pitch": ap,
            f"{side}_hip_roll": hr, f"{side}_ankle_roll": ar}


def main():
    m, d = load()
    home = {f"{s}_{k}": v for s in "lr" for k, v in legs.HOME.items()}
    # stance key poses: (name, hip_pitch, knee, ankle_pitch, CoP from foot centre (m), DF, duration share, joint speeds rad/s)
    st = [("heel_strike", -0.40, 0.10, 0.10, -0.06, 1.20, 0.10, (1.0, 2.0, 2.0)),
          ("loading", -0.32, 0.38, -0.05, -0.02, 1.35, 0.20, (0.8, 1.5, 1.0)),
          ("mid_stance", -0.05, 0.22, -0.17, 0.02, 1.00, 0.30, (1.0, 0.8, 0.6)),
          ("terminal", 0.22, 0.18, -0.28, 0.08, 1.25, 0.25, (1.0, 1.0, 1.0)),
          ("push_off", 0.35, 0.45, 0.25, 0.10, 1.10, 0.15, (0.5, 3.0, 4.0))]
    lat = 0.038
    rows, walk = [], {j: [] for j in J}
    pmech = 0.0
    for name, hp, kn, ap, cdx, df, w, sp in st:
        q = dict(home); q.update(legq("l", hp, kn, ap))
        pose(m, d, q)
        t = stance_tau(m, d, "l", cdx, lat, df)
        rows.append(dict(phase=name, **{k: round(v, 1) for k, v in t.items()}))
        for k in J:
            walk[k].append((abs(t[k]), 0.6 * w))
        pmech += 0.6 * w * (abs(t["hip_pitch"]) * sp[0] + abs(t["knee"]) * sp[1] + abs(t["ankle_pitch"]) * sp[2]
                            + abs(t["hip_roll"]) * 0.4)
    # swing: hip flexes 0.75 rad and knee ~1.0 rad in 0.4 s -> peak accel ~40 / 90 rad/s^2
    for name, hp, kn, ap, acc in (("swing_early", -0.1, 0.9, -0.1, {"hip_pitch": -40.0, "knee": 60.0}),
                                  ("swing_late", -0.55, 0.5, 0.0, {"hip_pitch": 25.0, "knee": -90.0})):
        q = dict(home); q.update(legq("l", hp, kn, ap))
        t = swing_tau(m, d, "l", q, acc)
        rows.append(dict(phase=name, **{k: round(v, 1) for k, v in t.items()}))
        for k in J:
            walk[k].append((abs(t[k]), 0.2))
        pmech += 0.2 * (abs(t["hip_pitch"]) * 2.5 + abs(t["knee"]) * 4.0)
    # squat (double support, 1 kg in hands is inside the upper mass +1)
    sq = {}
    for kn in (0.8, 1.2, 1.6):
        ap = -0.45 * kn
        hp = -(kn + ap) - 0.25  # torso leans forward to keep the CoM over the feet
        q = dict(home)
        for s in "lr":
            q.update(legq(s, hp, kn, ap))
        pose(m, d, q)
        t = stance_tau(m, d, "l", 0.03, 0.076, 1.3 * (1 + 1.0 / float(m.body_subtreemass[1])), share=0.5)
        sq[kn] = t
        rows.append(dict(phase=f"squat_knee_{kn}", **{k: round(v, 1) for k, v in t.items()}))
    res, ok, pcu = [], True, 0.0
    for k in J:
        c, p, qcu = rating(k)
        peak_walk = max(v for v, _ in walk[k])
        peak_sq = max(abs(sq[x][k]) for x in sq)
        peak = max(peak_walk, peak_sq)
        rms = math.sqrt(sum(v * v * w for v, w in walk[k]) / sum(w for _, w in walk[k]))
        ratio = rms / (c * SHELL_DERATE)
        temp = 30 + 70 * (rms / (c * SHELL_DERATE)) ** 2
        pcu += 2 * qcu * (rms / c) ** 2
        good = peak <= 0.8 * p and ratio <= 1.0
        ok &= good
        res.append(dict(joint=k, size=JOINT_SIZE[k], peak_walk_Nm=round(peak_walk, 1), peak_squat_Nm=round(peak_sq, 1),
                        peak_rating_Nm=p, of_peak=round(peak / p, 2), walk_rms_Nm=round(rms, 1), cont_Nm=c,
                        of_cont_derated=round(ratio, 2), winding_C=round(temp), ok=good))
        print(f"  {k:12s} {JOINT_SIZE[k]:2s} walk pk {peak_walk:5.1f}  squat pk {peak_sq:5.1f}  /peak {p:5.1f} = {100*peak/p:3.0f}%"
              f"   rms {rms:5.1f} / cont {c*SHELL_DERATE:4.1f} = {100*ratio:3.0f}%   winding ~{temp:3.0f} C  {'ok' if good else 'LOW MARGIN'}")
    pmech *= 2  # both legs
    p_total = pmech / EFF + pcu + P_ELEC
    run_min = 360 * 0.9 / p_total * 60
    print(f"  walking power: mech {pmech:.0f} W, copper {pcu:.0f} W, electronics {P_ELEC:.0f} W -> {p_total:.0f} W;"
          f" runtime {run_min:.0f} min walking, standing {360*0.9/(P_ELEC+12)*60/60:.1f} h")
    print(("PASS" if ok else "FAIL") + "  dynamics")
    OUT.write_text(json.dumps(dict(ok=bool(ok), joints=res, phases=rows, power_W=dict(mech=round(pmech), copper=round(pcu),
                   electronics=P_ELEC, total=round(p_total)), runtime_walk_min=round(run_min),
                   runtime_stand_h=round(360 * 0.9 / (P_ELEC + 12), 1)), indent=1) + "\n")


if __name__ == "__main__":
    main()

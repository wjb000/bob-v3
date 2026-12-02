"""Closed-loop scripted pick expert for BobV3Pick-v0.

The action depends only on what the robot can observe (tool point, cube, gripper, touch),
so its demonstrations are learnable by behaviour cloning. It drives the same 8-number
action the learner gets.

  approach: tool point to 10 cm above the cube, gripper open
  descend:  once over the cube, tool point to the cube centre
  close:    once at the cube, close the gripper
  lift:     once both pads touch, raise 13 cm
The legs crouch first if the planner needs a lower shoulder (low tables); for the 0.75 m table they stand.
"""

from __future__ import annotations

import numpy as np

from bob_env import CROUCH_SPEED, CTRL_DT, MAX_DQ, BobV3Env, Ik, crouch_qpos
from practical import arm_bumped, axes_from_mujoco, backoff_action, grasped, locate_on_counter


# The hand is turned 90 degrees about the forearm (cad/arm.py HAND_TURN) so it clears the thighs when the arm
# hangs. For a grasp the wrist rolls it back, so the jaws close across y and neither finger dips into the table.
GRASP_UP = np.array([0.0, 0.0, 0.008])  # grip 8 mm above the cube's centre: the tilted finger blades clear the table
ROLL_BACK = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])  # -90 degrees about the tool axis


def _tilt(a):
    """Tool frame pitched forward by a (rad) about world y, jaws across y: fingers reach out and down."""
    c, s = np.cos(-a), np.sin(-a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ ROLL_BACK


class Expert:
    def __init__(self, env: BobV3Env):
        self.env = env
        self.ik = Ik(env.m, "r")
        self.plan_for = None
        self.crouch = None
        self.rot = np.eye(3)
        self.bias = np.zeros(3)
        self.plan_q = {}
        self._renderer = None

    def _cube_from_camera(self):
        """Head-camera estimate of the cube centre. None if the camera or the colour is missing."""
        env = self.env
        if self._renderer is False:
            return None
        if self._renderer is None:
            try:
                import mujoco
                self._renderer = mujoco.Renderer(env.m, 120, 160)
            except Exception:
                self._renderer = False
                return None
        try:
            self._renderer.update_scene(env.d, camera="head_cam")
            rgb = self._renderer.render()
            cam = env.m.camera("head_cam").id
            # fovy is 70 degrees on the 120-pixel height.
            f = (120 / 2) / np.tan(np.deg2rad(70) / 2)
            K = np.array([[f * (160 / 120), 0, 79.5], [0, f, 59.5], [0, 0, 1]])
            hit = locate_on_counter(rgb, K, axes_from_mujoco(env.d.cam_xmat[cam]), env.d.cam_xpos[cam], 0.75)
        except Exception:
            self._renderer = False
            return None
        if hit is None:
            return None
        return hit + np.array([0.0, 0.0, 0.0225])

    def _plan(self, cube):
        """Choose the crouch and hand tilt once per cube position (deterministic in the cube pose)."""
        env, ik = self.env, self.ik
        q = env.d.qpos.copy()
        seeds = [q.copy()]
        s2 = q.copy()
        s2[ik.qadr] = [-0.9, 0.0, 0.0, -0.9, 1.6, 0.0]
        seeds.append(s2)
        for crouch in np.arange(0.0, 1.001, 0.1):
            for tilt in (0.0, 0.35, 0.7):
                for seed in seeds:
                    q0 = crouch_qpos(env.m, seed, crouch)
                    rot = _tilt(tilt)
                    good = True
                    sols = {}
                    for name, off in (("pre", [0, 0, 0.10]), ("grasp", GRASP_UP), ("up", [0, 0, 0.13])):
                        qa, ok = ik.solve(q0, cube + off, rot)
                        if not ok or not self._clear(q0, ik.qadr, qa):
                            good = False
                            break
                        q0 = q0.copy()
                        q0[ik.qadr] = qa
                        sols[name] = qa
                    if good:
                        self.plan_q = sols
                        return crouch, rot
        return 0.0, np.eye(3)

    def _clear(self, q, adr, qa) -> bool:
        """No contact except the fingers on the cube and the feet on the floor, with 1 cm of margin to the joint limits."""
        import mujoco

        if np.any(qa < self.ik.lo + 0.01) or np.any(qa > self.ik.hi - 0.01):
            return False
        m = self.env.m
        d = self._scratch = getattr(self, "_scratch", None) or mujoco.MjData(m)
        d.qpos[:] = q
        d.qpos[adr] = qa
        mujoco.mj_forward(m, d)
        for c in d.contact[:d.ncon]:
            n = m.geom(c.geom1).name + "|" + m.geom(c.geom2).name
            if "floor" in n or "cube" in n:
                continue
            return False
        return True

    def act(self) -> np.ndarray:
        env, d = self.env, self.env.d
        seen = self._cube_from_camera()
        cube = d.xpos[env.cube_body].copy() if seen is None else seen
        tcp = d.site_xpos[env.tcp].copy()
        key = tuple(np.round(env.cube_start, 4))
        if self.plan_for != key:
            self.crouch, self.rot = self._plan(env.cube_start.copy())
            self.plan_for = key
            self.bias[:] = 0
        touch = [d.sensordata[env.m.sensor_adr[s]] > 0.5 for s in env.touch]
        grip_q = d.qpos[env.grip_q]
        crouch_now = env.crouch_now()
        pairs = [(env.m.geom(c.geom1).name, env.m.geom(c.geom2).name) for c in d.contact[:d.ncon]]
        if arm_bumped(pairs):
            return backoff_action()
        grip = 1.0
        if grasped(sum(touch), grip_q):
            target, phase = env.cube_start + [0, 0, 0.13], "up"
            grip = -1.0
        elif np.linalg.norm(tcp - (cube + GRASP_UP)) < 0.015 or (any(touch) and np.linalg.norm(tcp[:2] - cube[:2]) < 0.02):
            target, phase = cube + GRASP_UP, "grasp"
            grip = -1.0
        elif np.linalg.norm(tcp[:2] - cube[:2]) < 0.02 and tcp[2] > cube[2] - 0.005:
            target, phase = cube + GRASP_UP, "grasp"
        elif tcp[2] < cube[2] + 0.06 and tcp[0] < cube[0] - 0.10:
            # the hand hangs below the table top: come up in front of the edge first
            target, phase = np.array([min(tcp[0], cube[0] - 0.16), cube[1], cube[2] + 0.12]), "pre"
        else:
            target, phase = cube + [0, 0, 0.10], "pre"
        a = np.zeros(8)
        if abs(crouch_now - self.crouch) > 0.02:
            a[7] = np.clip((self.crouch - env.crouch_target) / (CROUCH_SPEED * CTRL_DT), -1, 1)
            a[6] = 1.0
            return a
        # integral term on the tool point soaks up servo sag and model error
        self.bias = np.clip(self.bias + 0.15 * (target - tcp), -0.04, 0.04)
        seed = d.qpos.copy()
        if phase in self.plan_q:
            seed[self.ik.qadr] = self.plan_q[phase]
        qa, _ = self.ik.solve(seed, target + self.bias, self.rot, iters=40)
        a[:6] = np.clip((qa - d.ctrl[env.arm_act]) / MAX_DQ, -1, 1)
        a[6] = grip
        return a


def run_episode(env: BobV3Env, seed=None, frames=None, expert: Expert | None = None):
    expert = expert or Expert(env)
    obs, _ = env.reset(seed=seed)
    traj = {"obs": [], "act": []}
    success = False
    while True:
        a = expert.act()
        traj["obs"].append(obs if not isinstance(obs, dict) else obs["state"])
        traj["act"].append(a.astype(np.float32))
        obs, r, term, trunc, info = env.step(a)
        if frames is not None and env.steps % 2 == 0:
            frames.append(env.render())
        success = success or info["is_success"]
        if term or trunc:
            break
    return success, True, traj

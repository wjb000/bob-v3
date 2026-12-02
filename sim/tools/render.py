#!/usr/bin/env python3
"""Render Bob v3 poses to PNG with MuJoCo's offscreen renderer.

    .venv/bin/python sim/tools/render.py [out_dir]
"""
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "docs" / "img"
out.mkdir(parents=True, exist_ok=True)
m = mujoco.MjModel.from_xml_path(str(ROOT / "sim" / "bob_v3.xml"))
d = mujoco.MjData(m)
r = mujoco.Renderer(m, 1050, 1400)
opt = mujoco.MjvOption()
opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
views = {
    "hero": dict(az=145, el=-8, dist=3.0, look=(0.0, 0, 0.68)),
    "front": dict(az=180, el=-3, dist=3.1, look=(0.0, 0, 0.66)),
    "side": dict(az=90, el=-3, dist=3.1, look=(0.0, 0, 0.66)),
    "back": dict(az=-35, el=-10, dist=2.6, look=(0.0, 0, 0.72)),
    "tall": dict(az=140, el=-6, dist=3.2, look=(0.05, 0, 0.82)),
}
shots_inside = [("home", "hero", "inside_hero"), ("home", "back", "inside_back")]
shots = [("home", "hero"), ("home", "front"), ("home", "side"), ("counter", "hero"), ("floor", "hero"), ("shelf", "tall"),
         ("wave", "hero"), ("step", "hero"), ("home", "back")]
for key, view in shots:
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    v = views[view]
    cam.azimuth, cam.elevation, cam.distance = v["az"], v["el"], v["dist"]
    cam.lookat[:] = v["look"]
    r.update_scene(d, cam, opt)
    img = r.render()
    Image.fromarray(img).save(out / f"{key}_{view}.png")
    print("wrote", out / f"{key}_{view}.png")

opt.geomgroup[:] = [1, 0, 1, 0, 0, 0]  # bought parts only: motors, boards, battery
for key, view, name in shots_inside:
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    v = views[view]
    cam.azimuth, cam.elevation, cam.distance = v["az"], v["el"], v["dist"]
    cam.lookat[:] = v["look"]
    r.update_scene(d, cam, opt)
    Image.fromarray(r.render()).save(out / f"{name}.png", optimize=True)
    print("wrote", out / f"{name}.png")

#!/usr/bin/env python3
"""Build bob_v3_legged.glb and data_legged.json without touching wheeled outputs.

Upper-body meshes stay in the wheeled zero-pose frame. A lift joint locked at
470 mm raises the torso, arms and head to the standing height. Pelvis and legs
are modelled in that standing frame (cad/legs.py).

    python3 tools/make_legged_glb.py [dst_dir]

Default dst is cad/legged/ in this repo. Does not overwrite cad/scene.json,
cad/stl, sim/bob_v3.xml, or the wheeled data.json / bob_v3.glb.
"""

from __future__ import annotations

import hashlib
import json
import os
import sys
import tempfile
from pathlib import Path

import numpy as np
import trimesh
from cadquery import exporters

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "cad"))
os.environ["BOB_VARIANT"] = "legged"

import legs  # noqa: E402
import actuators as A  # noqa: E402
import robot  # noqa: E402

# Same palette as tools/publish.py so the two models match in the viewer.
COLORS = {
    "shell": [22, 23, 26], "dark": [13, 13, 14], "frame": [41, 43, 48], "accent": [0, 127, 255],
    "actuator": [52, 52, 58], "electronics": [40, 110, 70], "battery": [90, 140, 50], "metal": [190, 192, 198],
    "wheel": [24, 24, 24], "anodised": [115, 120, 128], "alu": [166, 171, 178], "steel": [191, 194, 199],
    "black": [20, 20, 23], "rubber": [30, 30, 30], "green": [132, 204, 22], "lime": [159, 226, 58], "skin": [207, 211, 215], "visor": [8, 9, 12],
}

SKIP_LINKS = {"base", "lift_mid", "lift_upper", "wheel_l", "wheel_r"}
SKIP_PREFIX = (
    "base_", "col_", "wheel_", "caster", "hub_", "battery", "b12c", "shelf_", "ddsm",
    "light_base", "main_switch", "reg_12v", "cable_trough", "joiner_", "leadscrew",
    "coupler", "t8_nut", "lift_motor", "tmc2209",
)
# Prefer the legged export (BOB_VARIANT=legged python3 cad/export.py): its upper body has the
# legged arm lengths. Fall back to the wheeled meshes.
LEGGED_EXPORT = (ROOT / "cad" / "legged" / "scene.json").exists()
_SCENE_DIR = ROOT / "cad" / "legged" if LEGGED_EXPORT else ROOT / "cad"
WHEELED_SCENE = json.loads((_SCENE_DIR / "scene.json").read_text())
VIEWER = _SCENE_DIR / "viewer"
if not VIEWER.exists():
    VIEWER = ROOT / "cad" / "placed"
SITE_DATA = ROOT.parent / "site-patch" / "bob-v3" / "data.json"
if not SITE_DATA.exists():
    SITE_DATA = None


def _colorize(mesh, color):
    rgb = COLORS.get(color, COLORS["frame"])
    mesh.visual = trimesh.visual.ColorVisuals(mesh, face_colors=np.tile([*rgb, 255], (len(mesh.faces), 1)))
    return mesh


def _to_mesh(solid):
    shape = solid.val() if hasattr(solid, "val") else solid
    with tempfile.NamedTemporaryFile(suffix=".stl", delete=False) as f:
        path = f.name
    exporters.export(shape, path, tolerance=0.12, angularTolerance=0.25)
    mesh = trimesh.load_mesh(path)
    Path(path).unlink(missing_ok=True)
    if isinstance(mesh, trimesh.Scene):
        mesh = mesh.dump(concatenate=True)
    return mesh


def _joint(j):
    d = dict(name=j.name, kind=j.kind, parent=j.parent, child=j.child,
             anchor=list(j.anchor), axis=list(j.axis), range=list(j.range), actuator=j.actuator or "")
    if j.mimic:
        d["mimic"] = j.mimic
        if getattr(j, "mimic_coef", 1) != 1:
            d["mimic_coef"] = j.mimic_coef
    return d


def main():
    dst = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / "cad" / "legged"
    dst.mkdir(parents=True, exist_ok=True)

    items = []
    scene = trimesh.Scene()

    def add(name, mesh, link, group, kind, color, mass=0, **kw):
        if mesh is None or getattr(mesh, "is_empty", False):
            return
        if isinstance(mesh, trimesh.Scene):
            mesh = mesh.dump(concatenate=True)
        _colorize(mesh, color)
        scene.add_geometry(mesh, node_name=name, geom_name=name)
        items.append(dict(name=name, file=f"{name}.stl", link=link, group=group, kind=kind,
                          color=color, material=kw.get("material", ""), mass_g=mass or 0,
                          print=kw.get("print", ""), note=kw.get("note", ""), bom=kw.get("bom", "")))

    n_up = 0
    leg_names = {p.name for p in legs.parts()} | {b.name for b in legs.bought()}
    for name, j, s, pa, ch, loc in A.placed():
        if any(k in j for k in ("hip_", "knee", "ankle_")):
            leg_names |= {name, f"{name}_cap", f"{name}_boss"}
    for it in WHEELED_SCENE["items"]:
        n = it["name"]
        if LEGGED_EXPORT:
            if n in leg_names:
                continue
        elif it["link"] in SKIP_LINKS or n in SKIP_PREFIX or n.startswith(SKIP_PREFIX):
            continue
        path = VIEWER / it["file"]
        if not path.exists():
            path = _SCENE_DIR / "placed" / it["file"]
        if not path.exists():
            continue
        col = it.get("color", "shell")
        if n.startswith("act_") and col in ("anodised", "black"):
            col = "skin"  # Rev E: in-house actuator housings and caps in light grey PETG/anodise, so joints read as one body
        add(n, trimesh.load_mesh(path), it["link"], it.get("group", "torso"),
            it.get("kind", "print"), col, it.get("mass_g") or 0,
            material=it.get("material", ""), print=it.get("print", ""), note=it.get("note", ""),
            bom=it.get("bom", ""))
        n_up += 1

    for p in legs.parts():
        add(p.name, _to_mesh(p.solid), p.link, p.group, "print", p.color, 0, note=p.note or "")
    for b in legs.bought():
        add(b.name, _to_mesh(b.solid), b.link, b.group, b.kind, b.look or "wheel", b.mass_g or 0)
    n_leg_act = 0
    for name, j, s, pa, ch, loc in A.placed():
        if not any(k in j for k in ("hip_", "knee", "ankle_")):
            continue
        housing, cap, boss = loc[0], loc[1], loc[2]
        m = A.SIZES[s]["mass"]
        add(name, _to_mesh(housing), pa, "base", "actuator", "skin", m * (1 - A.CHILD_FRAC), bom=f"a1b_{s}")
        add(f"{name}_cap", _to_mesh(cap), pa, "base", "actuator", "skin", 0)
        add(f"{name}_boss", _to_mesh(boss), ch, "base", "actuator", "steel", m * A.CHILD_FRAC)
        n_leg_act += 1

    raw = scene.export(file_type="glb")
    # locked lift: same axis as the wheeled column, range pinned at the standing height
    lift = dict(name="lift", kind="slide", parent="base", child="lift",
                anchor=[0.0, 0.0, 0.0], axis=[0.0, 0.0, 1.0],
                range=[legs.STANDING_LIFT_M, legs.STANDING_LIFT_M], actuator="")
    js = [lift] + [_joint(j) for j in robot.joints()]
    links = {}
    for it in items:
        links.setdefault(it["link"], dict(mass_g=0.0))
        links[it["link"]]["mass_g"] = round(links[it["link"]]["mass_g"] + (it["mass_g"] or 0), 1)

    poses = {
        "home": robot.legged_home(),
        "zero": {**{f"{s}_{k}": 0.0 for s in "lr" for k in legs.HOME}, "lift": legs.STANDING_LIFT_M},
        "stand": {**robot.legged_home()},
    }

    sha1 = hashlib.sha1(raw).hexdigest()[:10]
    glb_name = f"bob_v3_legged.glb?v={sha1}"
    (dst / "bob_v3_legged.glb").write_bytes(raw)

    data = {}
    if SITE_DATA and SITE_DATA.exists():
        data = json.loads(SITE_DATA.read_text())
    data["glb"] = glb_name
    data["variant"] = "legged"
    data["scene"] = dict(
        joints=js, poses=poses, links=links, items=items,
        dims=WHEELED_SCENE.get("dims") or data.get("scene", {}).get("dims") or {"units": "mm"},
    )
    sys.path.insert(0, str(ROOT / "docs"))
    from bom_legged import rows as bom_rows
    brow, total, have = bom_rows()
    data["bom"] = dict(rows=brow, total=total, have=have, energy_wh=360,
                       runtime="About 58 minutes of walking at about 330 W (sim/check_dynamics.py), around 7 hours standing, from one 360 Wh 21700 pack inside the chest.")
    # Parts list follows the variant: drop wheeled-base prints, add the new lower-body shells.
    drop = {"base", "mast"}  # group names on the wheeled prints
    name_drop = ("base_", "col_", "wheel_", "caster", "hub_", "battery_cradle", "joiner_")
    old_parts = [p for p in (data.get("parts") or []) if p.get("group") not in drop
                 and not str(p.get("name","")).startswith(name_drop)]
    new_parts = []
    for it in items:
        if it.get("kind") not in ("print", "") and it.get("print") == "":
            # printed limb shells have kind print or default
            pass
        if it["link"] in {x["link"] for x in old_parts if x.get("link")} and it["name"] in {x["name"] for x in old_parts}:
            continue
        if any(it["name"].startswith(p) for p in ("act_", "battery", "lidar", "imu", "estop", "main_switch", "charge", "contactor", "fuses", "buck_", "foot_pad")):
            continue
        if it["link"] in ("base", "l_thigh", "r_thigh", "l_shank", "r_shank", "l_foot", "r_foot", "l_hip_yaw", "r_hip_yaw", "l_hip_roll", "r_hip_roll", "l_ankle", "r_ankle") or "shell" in it["name"] or it["name"].startswith(("pelvis", "thigh", "shank", "foot_", "seam_")):
            new_parts.append(dict(name=it["name"], qty=1, group="base" if it["link"]=="base" else "leg",
                                  link=it["link"], material="PETG", color=it.get("color") or "shell",
                                  note=it.get("note") or "", walls=5, infill=30))
    data["parts"] = old_parts + new_parts
    man = ROOT / "cad" / "legged" / "reports" / "manifest.json"
    if LEGGED_EXPORT and man.exists():
        # print list and zip straight from the legged export: every STL oriented for the bed
        import zipfile
        mf = json.loads(man.read_text())
        data["parts"] = mf["parts"]
        data["print_mass_g"] = mf.get("print_mass_g")
        stl = ROOT / "cad" / "legged" / "stl"
        with zipfile.ZipFile(dst / "bob-v3-legged-print-files.zip", "w", zipfile.ZIP_DEFLATED) as z:
            for q in mf["parts"]:
                z.write(stl / f"{q['name']}.stl", f"bob-v3-legged/stl/{q['name']}.stl")
            z.writestr("bob-v3-legged/manifest.json", man.read_text())
            for doc in ("PRINT.md", "docs/LEGGED.md"):
                if (ROOT / doc).exists():
                    z.write(ROOT / doc, f"bob-v3-legged/{Path(doc).name}")
        print(f"wrote {dst / 'bob-v3-legged-print-files.zip'} ({len(mf['parts'])} prints)")
    text = json.dumps(data, separators=(",", ":"))
    (dst / "data_legged.json").write_text(text)
    md5 = hashlib.md5(text.encode()).hexdigest()[:10]
    print(f"wrote {dst / 'bob_v3_legged.glb'} ({len(raw)/1e6:.2f} MB, sha1 {sha1})")
    print(f"wrote {dst / 'data_legged.json'} ({len(text)/1e3:.1f} kB, md5 {md5})")
    print(f"meshes: {n_up} upper + {len(items)-n_up} leg ({n_leg_act} actuators), {len(js)} joints")
    if len(raw) > 8.5e6:
        print("WARNING: GLB is over 8.5 MB")
    # hint file for the site bump
    (dst / "HASHES.txt").write_text(f"data_legged.json md5={md5}\nbob_v3_legged.glb sha1={sha1}\n")


if __name__ == "__main__":
    main()

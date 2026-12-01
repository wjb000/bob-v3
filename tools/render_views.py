#!/usr/bin/env python3
"""Front and 3/4 stills of a Bob GLB, written as PNG."""
from __future__ import annotations
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
import trimesh

W, H = 800, 1000
BG = (11, 14, 19, 255)

def look_at(eye, target, up):
    f = target - eye
    f = f / (np.linalg.norm(f) + 1e-9)
    r = np.cross(f, up)
    r = r / (np.linalg.norm(r) + 1e-9)
    u = np.cross(r, f)
    return r, u, f

def render(mesh, eye, target, up, out: Path):
    r, u, f = look_at(np.array(eye, float), np.array(target, float), np.array(up, float))
    v = np.asarray(mesh.vertices)
    rel = v - eye
    cam = np.stack((rel @ r, rel @ u, rel @ f), axis=1)
    x, y, z = cam[:, 0], cam[:, 1], cam[:, 2]
    span = max(x.max() - x.min(), y.max() - y.min(), 1.0)
    scale = 0.86 * min(W, H) / span
    cx, cy = (x.min() + x.max()) / 2, (y.min() + y.max()) / 2
    px = ((x - cx) * scale + W / 2)
    py = (H / 2 - (y - cy) * scale)
    faces = np.asarray(mesh.faces)
    fz = z[faces].mean(axis=1)
    order = np.argsort(-fz)  # far first
    if hasattr(mesh.visual, "face_colors") and mesh.visual.face_colors is not None and len(mesh.visual.face_colors) == len(faces):
        fc = np.asarray(mesh.visual.face_colors)
    else:
        fc = np.full((len(faces), 4), (80, 80, 90, 255), np.uint8)
    nrm = mesh.face_normals
    light = np.array([0.35, 0.25, 0.9])
    img = Image.new("RGBA", (W, H), BG)
    draw = ImageDraw.Draw(img, "RGBA")
    # decimate draw: skip tiny/back faces
    step = max(1, len(order) // 180000)
    for i in order[::step]:
        pts = list(zip(px[faces[i]], py[faces[i]]))
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        if max(xs) < 0 or min(xs) >= W or max(ys) < 0 or min(ys) >= H:
            continue
        lit = float(np.clip(0.40 + 0.60 * abs(nrm[i] @ light), 0.18, 1.0))
        col = tuple(int(min(255, c * lit)) for c in fc[i][:3]) + (255,)
        draw.polygon(pts, fill=col)
    img.save(out)
    print("wrote", out, out.stat().st_size)

def main():
    src, prefix = Path(sys.argv[1]), Path(sys.argv[2])
    prefix.parent.mkdir(parents=True, exist_ok=True)
    scene = trimesh.load(src, force="scene")
    mesh = scene.dump(concatenate=True)
    if len(mesh.faces) > 120000:
        try:
            mesh = mesh.simplify_quadric_decimation(120000)
        except Exception:
            pass
    b = mesh.bounds
    mid = (b[0] + b[1]) / 2
    height = b[1][2] - b[0][2]
    dist = max(height, b[1][0] - b[0][0], b[1][1] - b[0][1]) * 1.55
    render(mesh, mid + np.array([dist, 0, height * 0.04]), mid, (0, 0, 1), Path(str(prefix) + "-front.png"))
    render(mesh, mid + np.array([dist * 0.85, -dist * 0.7, height * 0.15]), mid, (0, 0, 1), Path(str(prefix) + "-threequarter.png"))

if __name__ == "__main__":
    main()

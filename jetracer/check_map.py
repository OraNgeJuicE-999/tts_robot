#!/usr/bin/env python3
"""Check a SLAM map of factory.usda against the true walls from build_factory_usda.py.

    python3 check_map.py ~/tts_robot/maps/factory_with_objects01.yaml [more.yaml ...]

For each map prints, per room, how far the mapped wall pixels are from the
true wall faces (median / 90th percentile, metres), and writes
<map>_check.png next to the map: the map with the true walls drawn in red.

The map frame is the robot's spawn pose (ROBOT_START, facing +Y), which is
where slam_toolbox starts its map -- so the map is rotated 90 deg vs the scene.
Needs numpy, pillow and pyyaml.
"""

import importlib.util
import os
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("gen", os.path.join(HERE, "build_factory_usda.py"))
gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gen)


def true_walls():
    walls = []
    orig = gen.box

    def box(name, center, size, color, indent="        "):
        if size[2] >= 2.9 and center[2] > 1.4:   # full-height walls only
            walls.append((center[0] - size[0] / 2, center[1] - size[1] / 2,
                          center[0] + size[0] / 2, center[1] + size[1] / 2))
        return orig(name, center, size, color, indent)

    gen.box = box
    try:
        gen.environment()
    finally:
        gen.box = orig
    return np.array(walls)


def check(map_yaml, walls):
    meta = yaml.safe_load(open(map_yaml))
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    img_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), meta["image"])
    im = np.array(Image.open(img_path))
    H = im.shape[0]
    sx, sy = gen.ROBOT_START[0], gen.ROBOT_START[1]

    # occupied pixels -> world coordinates (map frame = spawn pose facing +Y)
    rows, cols = np.nonzero(im < 50)
    mx = ox + (cols + 0.5) * res
    my = oy + (H - 1 - rows + 0.5) * res
    wx, wy = sx - my, sy + mx
    d = np.full(len(wx), 1e9)
    for i in range(0, len(walls), 40):
        w = walls[i:i + 40]
        dx = np.maximum(0, np.maximum(w[None, :, 0] - wx[:, None], wx[:, None] - w[None, :, 2]))
        dy = np.maximum(0, np.maximum(w[None, :, 1] - wy[:, None], wy[:, None] - w[None, :, 3]))
        d = np.minimum(d, np.hypot(dx, dy).min(1))
    on_wall = d < 1.0

    free = (im > 250).sum()
    print(f"\n{os.path.basename(map_yaml)}: {im.shape[1]}x{H} px, occupied {len(d)}, free {free}")
    print(f"  {'room':22s} {'median':>7s} {'p90':>6s} {'wall px':>8s}")
    for name, cx, y0, w, dd, _ in gen.ROOMS:
        s = on_wall & (np.abs(wx - cx) < w / 2 + 1) & (wy > y0 - 1) & (wy < y0 + dd + 1)
        if not s.any():
            print(f"  {name:22s}   not mapped")
            continue
        print(f"  {name:22s} {np.median(d[s]):7.2f} {np.percentile(d[s], 90):6.2f} {s.sum():8d}")
    print(f"  {'ALL':22s} {np.median(d[on_wall]):7.2f} {np.percentile(d[on_wall], 90):6.2f} {on_wall.sum():8d}")
    print(f"  occupied pixels > 1 m from any wall (props / clutter / errors): {(~on_wall).sum()} "
          f"({100 * (~on_wall).mean():.0f}%)")

    # overlay
    rgb = Image.open(img_path).convert("RGB")
    draw = ImageDraw.Draw(rgb)

    def px(x, y):
        mxx, myy = y - sy, -(x - sx)
        return (mxx - ox) / res, H - 1 - (myy - oy) / res

    for x0, y0, x1, y1 in walls:
        a, b = px(x0, y0), px(x1, y1)
        draw.rectangle([min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1])], outline=(230, 30, 30))
    for name, cx, y0, w, dd, _ in gen.ROOMS:
        x, y = px(cx, y0 + dd / 2)
        draw.text((x - 20, y), name.split("_")[1], fill=(0, 0, 255))
    out = os.path.splitext(img_path)[0] + "_check.png"
    rgb.save(out)
    print(f"  overlay: {out}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    W = true_walls()
    for y in sys.argv[1:]:
        check(os.path.expanduser(y), W)

#!/usr/bin/env python3
"""Can the navigation stack's own A* reach every room on a saved map?

    python3 check_reachability.py ~/tts_robot/maps/factory_with_objects01.yaml [more.yaml ...]

Runs jetracer_navigation's ROS-free AStarImplementation (same inflation as
a_star_planner.py) from the spawn point to a free spot near the middle of
each room of build_factory_usda.py's layout. Unknown space counts as blocked,
as in a_star_planner. Prints found / no path, path length and time.
"""

import importlib.util
import os
import sys
import time

import numpy as np
import yaml
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.expanduser("~/tts_robot/ttsnav_ws/src/jetracer_navigation"))
from jetracer_navigation.a_star import AStarImplementation          # noqa: E402
from jetracer_navigation.utils import inflated_obstacles            # noqa: E402
from jetracer_navigation.primitives import PixelCoords             # noqa: E402

_spec = importlib.util.spec_from_file_location("gen", os.path.join(HERE, "build_factory_usda.py"))
gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gen)

INFLATION = 12   # px, as in a_star_planner.py (0.6 m at 0.05 m/px)


def load(map_yaml):
    meta = yaml.safe_load(open(map_yaml))
    img = np.array(Image.open(os.path.join(os.path.dirname(os.path.abspath(map_yaml)), meta["image"])))
    grid = np.flipud(img)                       # PGM row 0 is the top; /map row 0 is the bottom
    binary = np.zeros(grid.shape, np.uint8)
    binary[grid < 250] = 1                      # occupied (0) and unknown (205) are both blocked
    return binary, meta["resolution"], meta["origin"]


def to_px(wx, wy, res, origin):
    sx, sy = gen.ROBOT_START[0], gen.ROBOT_START[1]
    mx, my = wy - sy, -(wx - sx)                # world -> map (map frame = spawn pose facing +Y)
    return int((mx - origin[0]) / res), int((my - origin[1]) / res)


def nearest_free(inflated, px, py, max_r=200):
    h, w = inflated.shape
    for r in range(max_r):
        for dx in range(-r, r + 1):
            for dy in (-r, r) if abs(dx) != r else range(-r, r + 1):
                x, y = px + dx, py + dy
                if 0 <= x < w and 0 <= y < h and inflated[y, x] == 0:
                    return x, y
    return None


def check(map_yaml):
    binary, res, origin = load(map_yaml)
    inflated = inflated_obstacles(binary.copy(), INFLATION)
    start = to_px(*gen.ROBOT_START[:2], res, origin)
    print(f"\n{os.path.basename(map_yaml)}  (start {start}, map {binary.shape[1]}x{binary.shape[0]})")
    ok = 0
    for name, cx, y0, w, d, _ in gen.ROOMS:
        if name == gen.START_ROOM:
            continue
        goal = nearest_free(inflated, *to_px(cx, y0 + d / 2, res, origin))
        if goal is None:
            print(f"  {name:22s} no free cell near the room centre")
            continue
        t0 = time.time()
        path, _ = AStarImplementation(binary, PixelCoords(*start), PixelCoords(*goal),
                                      goal_threshold=3, inflation_radius=INFLATION).plan()
        dt = time.time() - t0
        if path:
            ok += 1
            print(f"  {name:22s} path found, {len(path) * res:6.1f} m  ({dt:.1f} s)")
        else:
            print(f"  {name:22s} NO PATH  ({dt:.1f} s)")
    print(f"  reachable: {ok}/{len(gen.ROOMS) - 1} rooms")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for y in sys.argv[1:]:
        check(os.path.expanduser(y))

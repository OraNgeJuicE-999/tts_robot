"""Conveyor footprints of the factory scene, in the SLAM map frame.

The 2D map only shows a conveyor's legs (the belt is above the lidar), so A*
happily plans under belts -- and whatever stands under them traps the car.
This gives the real belt rectangles (from build_factory_usda.py's room layout,
shifted by the same per-room alignment make_factory_locations.py uses for the
pins) so route tools can draw them and check paths against them.

    from factory_obstacles import conveyor_rects
    rects = conveyor_rects("~/tts_robot/maps/factory_with_objects01.yaml")
    # -> [(room_label, prop_name, (mx0, my0, mx1, my1)), ...]   axis-aligned, metres
"""

import contextlib
import functools
import io
import os

import numpy as np
from scipy import ndimage

import build_factory_usda as gen
import make_factory_locations as mfl


@functools.lru_cache(maxsize=4)
def conveyor_rects(map_yaml):
    frame = mfl.MapFrame(os.path.expanduser(map_yaml))
    walls = mfl.true_walls()
    occupied = ndimage.binary_dilation(frame.img < 50, iterations=2)
    doors = gen.derive_doors()
    out = []
    for room in gen.ROOMS:
        name, cx, y0, w, d, fn = room
        r = gen.Room(name, cx, y0, w, d, doors[name],
                     start=gen.ROBOT_START[:2] if name == gen.START_ROOM else None)
        with contextlib.redirect_stdout(io.StringIO()):
            fn(r)
        belts = [f for f in r.floor if f[0].startswith("Conveyor")]
        if not belts:
            continue
        dcol, drow, _ = mfl.align_room(frame, room, walls, occupied)
        for prop, lx0, ly0, lx1, ly1 in belts:
            corners = []
            for wx, wy in ((cx + lx0, y0 + ly0), (cx + lx1, y0 + ly1)):
                col, row = frame.map_to_px(*frame.world_to_map(wx, wy))
                corners.append(frame.px_to_map(col + dcol, row + drow))
            (ax, ay), (bx, by) = corners
            out.append((mfl.ROOM_NAMES[name], prop, (min(ax, bx), min(ay, by), max(ax, bx), max(ay, by))))
    return tuple(out)


def path_hits(points_m, rects, margin=0.0):
    """Indices of rects that a polyline (list of (mx, my) metres) passes through,
    with rects grown by `margin` metres (e.g. the car's half width)."""
    hits = set()
    pts = np.asarray(points_m, dtype=float)
    if len(pts) == 0:
        return hits
    # sample every 5 cm along the polyline
    samples = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        n = max(1, int(np.hypot(*(b - a)) / 0.05))
        samples += [a + (b - a) * t for t in np.linspace(0, 1, n + 1)[1:]]
    s = np.array(samples)
    for i, (_, _, (x0, y0, x1, y1)) in enumerate(rects):
        inside = (s[:, 0] >= x0 - margin) & (s[:, 0] <= x1 + margin) & (s[:, 1] >= y0 - margin) & (s[:, 1] <= y1 + margin)
        if inside.any():
            hits.add(i)
    return hits

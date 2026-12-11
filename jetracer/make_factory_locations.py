#!/usr/bin/env python3
"""Pin every factory room on a SLAM map and build its survey courses.

    python3 make_factory_locations.py ~/tts_robot/maps/factory_with_objects01.yaml

SLAM maps of the factory are a little warped (up to ~1.5 m in the far
halls), so room positions can't just be converted from the scene layout.
For each room this script slides that room's true walls (from
build_factory_usda.py) over the map until they line up best with the mapped
walls, then puts the room's waypoint at the most open free spot near the
middle of the aligned room. Everything is in the map's own frame -- the frame
AMCL, A* and goal_bridge work in.

Each room also gets a sweep: points spread evenly over its open floor
(snapped to spots with clearance), visited back and forth starting and ending
at the room's pin, so the robot drives the whole room instead of passing by.

Writes:
  config/locations_factory.json   locations (room pins, <ROOM>_SWnn sweep points, START) and courses:
                                    quick_survey           every room pin once
                                    sweep_<room>           one room swept, pin -> sweep points -> pin (x12)
                                    full_survey            all 12 sweeps linked, then START
                                  (goal_bridge's "sweep" command combines any rooms' sweeps on demand)
  <map>_locations.png             the map with every pin, sweep point and sweep order drawn on it
"""

import importlib.util
import json
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage, signal

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("gen", os.path.join(HERE, "build_factory_usda.py"))
gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gen)

OUT_JSON = os.path.expanduser("~/tts_robot/ttsnav_ws/src/jetracer_navigation/config/locations_factory.json")

# waypoint names used by goal_bridge / the robot server ("navigate PRODUCTION")
ROOM_NAMES = {
    "Hall_A_Assembly": "ASSEMBLY", "Hall_B_Warehouse": "WAREHOUSE", "Hall_C_Loading": "LOADING_BAY",
    "Hall_D_Storage": "STORAGE", "Hall_E_Office": "OFFICE", "Hall_F_BreakRoom": "BREAK_ROOM",
    "Hall_G_Medical": "MEDICAL", "Hall_H_Meeting": "MEETING", "Hall_I_Production": "PRODUCTION",
    "Hall_J_MachineShop": "MACHINE_SHOP", "Hall_K_Shipping": "SHIPPING", "Hall_L_HeavyStores": "HEAVY_STORES",
}
# every room once, each leg between connected rooms, ending back at the start
# (also the room order of full_survey)
SURVEY = ["ASSEMBLY", "WAREHOUSE", "PRODUCTION", "HEAVY_STORES", "MACHINE_SHOP", "LOADING_BAY",
          "STORAGE", "SHIPPING", "MEETING", "MEDICAL", "BREAK_ROOM", "OFFICE", "START"]

SEARCH_M = 3.0          # how far a room may have drifted on the map (each axis)
MIN_CLEARANCE_M = 1.2   # room pin must be at least this far from anything mapped
SWEEP_CLEARANCE_M = 1.0  # sweep points: at least this far from anything (A* pads obstacles by 0.6 m)
SWEEP_INSET_M = 1.5      # keep sweep points this far inside the walls
SWEEP_MIN_GAP_M = 2.5    # drop sweep points closer than this to the pin or to each other


def true_walls():
    walls, orig = [], gen.box

    def box(name, center, size, color, indent="        "):
        if size[2] >= 2.9 and center[2] > 1.4:
            walls.append((center[0] - size[0] / 2, center[1] - size[1] / 2,
                          center[0] + size[0] / 2, center[1] + size[1] / 2))
        return orig(name, center, size, color, indent)

    gen.box = box
    try:
        gen.environment()
    finally:
        gen.box = orig
    return walls


class MapFrame:
    """Pixel <-> map <-> scene-world conversions for one saved map."""

    def __init__(self, map_yaml):
        meta = yaml.safe_load(open(map_yaml))
        self.res, (self.ox, self.oy, _) = meta["resolution"], meta["origin"]
        self.img_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), meta["image"])
        self.img = np.array(Image.open(self.img_path))
        self.H, self.W = self.img.shape
        self.sx, self.sy = gen.ROBOT_START[0], gen.ROBOT_START[1]

    def world_to_map(self, wx, wy):        # scene world -> map frame (spawn pose facing +Y)
        return wy - self.sy, -(wx - self.sx)

    def map_to_px(self, mx, my):           # map frame -> image (col, row)
        return (mx - self.ox) / self.res, self.H - 1 - (my - self.oy) / self.res

    def px_to_map(self, col, row):
        return self.ox + (col + 0.5) * self.res, self.oy + (self.H - 1 - row + 0.5) * self.res

    def world_rect_px(self, x0, y0, x1, y1):
        a = self.map_to_px(*self.world_to_map(x0, y0))
        b = self.map_to_px(*self.world_to_map(x1, y1))
        return (int(round(min(a[0], b[0]))), int(round(min(a[1], b[1]))),
                int(round(max(a[0], b[0]))), int(round(max(a[1], b[1]))))


def align_room(frame, room, walls, occupied):
    """Best (dcol, drow) pixel shift of this room's true walls onto the map."""
    name, cx, y0, w, d, _ = room
    margin = 1.0
    c0, r0, c1, r1 = frame.world_rect_px(cx - w / 2 - margin, y0 - margin, cx + w / 2 + margin, y0 + d + margin)
    pad = int(SEARCH_M / frame.res)
    template = np.zeros((r1 - r0 + 1, c1 - c0 + 1), np.float32)
    for (x0, yy0, x1, yy1) in walls:
        if x1 < cx - w / 2 - margin or x0 > cx + w / 2 + margin or yy1 < y0 - margin or yy0 > y0 + d + margin:
            continue
        a0, b0, a1, b1 = frame.world_rect_px(x0, yy0, x1, yy1)
        template[max(b0 - r0, 0):max(b1 - r0 + 1, 0), max(a0 - c0, 0):max(a1 - c0 + 1, 0)] = 1.0
    # pad the map so rooms at its edge get the full +-SEARCH_M window too
    big = np.pad(occupied, pad + max(0, -min(r0, c0)) + 1).astype(np.float32)
    off = pad + max(0, -min(r0, c0)) + 1
    window = big[r0 - pad + off:r1 + pad + off + 1, c0 - pad + off:c1 + pad + off + 1]
    score = signal.fftconvolve(window, template[::-1, ::-1], mode="valid")   # cross-correlation
    br, bc = np.unravel_index(np.argmax(score), score.shape)
    return bc - pad, br - pad, float(score.max() / max(template.sum(), 1))


def sweep_points(frame, clearance, rect_px, pin_px, area_m2):
    """Evenly spread points over the room's open floor, ordered back and forth
    (boustrophedon) so that pin -> points -> pin is short. Returns [(col, row)]."""
    c0, r0, c1, r1 = rect_px
    target = 6 if area_m2 <= 400 else (10 if area_m2 <= 800 else 12)
    w_m, h_m = (c1 - c0) * frame.res, (r1 - r0) * frame.res
    spacing = math.sqrt(w_m * h_m / target)
    nx, ny = max(2, round(w_m / spacing)), max(2, round(h_m / spacing))
    ok = clearance >= SWEEP_CLEARANCE_M
    snap_r = int(spacing / 2 / frame.res)
    grid = []
    for j in range(ny):
        row = []
        for i in range(nx):
            gc = int(c0 + (i + 0.5) * (c1 - c0) / nx)
            gr = int(r0 + (j + 0.5) * (r1 - r0) / ny)
            # snap to the most open allowed spot nearby (staying inside the room rectangle)
            a0, a1 = max(gc - snap_r, c0), min(gc + snap_r, c1)
            b0, b1 = max(gr - snap_r, r0), min(gr + snap_r, r1)
            win = np.where(ok[b0:b1 + 1, a0:a1 + 1], clearance[b0:b1 + 1, a0:a1 + 1], -1.0)
            if win.max() < SWEEP_CLEARANCE_M:
                row.append(None)
                continue
            # prefer staying near the grid point, among cells with good clearance
            bb, aa = np.mgrid[b0:b1 + 1, a0:a1 + 1]
            score = np.minimum(win, 2.5) - 0.05 * np.hypot(bb - gr, aa - gc) * frame.res
            k = np.unravel_index(np.argmax(np.where(win >= SWEEP_CLEARANCE_M, score, -1e9)), win.shape)
            row.append((a0 + k[1], b0 + k[0]))
        grid.append(row)

    def order(rows_first, flip_rows, flip_cols):
        g = grid if rows_first else [list(col) for col in zip(*grid)]
        g = g[::-1] if flip_rows else g
        seq = []
        for k, line in enumerate(g):
            line = line[::-1] if (k % 2 == 1) != flip_cols else line
            seq += [p for p in line if p is not None]
        return seq

    def length(seq):
        pts = [pin_px] + seq + [pin_px]
        return sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))

    best = min((order(rf, fr, fc) for rf in (True, False) for fr in (False, True) for fc in (False, True)),
               key=length)
    gap = SWEEP_MIN_GAP_M / frame.res
    out = []
    for p in best:
        if math.dist(p, pin_px) >= gap and all(math.dist(p, q) >= gap for q in out):
            out.append(p)
    return out


# --- hand-made route fixes (2026-10-08, from driving the car) ----------------------------
# The map only shows conveyor LEGS (the belts are above the lidar), so A* plans under
# belts -- and things standing under them trap the car. These rooms get hand-made pins
# and sweep orders that keep every leg in the open aisles (check the result with
# draw_survey_routes.py, which draws the real belt footprints from factory_obstacles.py).
# Point specs: "NAME_SWnn" = that GENERATED sweep point, ("mid", a, b) = halfway between
# two generated points, ("at", x, y) = map-frame metres (factory_with_objects01).
# Every resolved point is snapped to the nearest spot with MIN_CLEARANCE_M.
ROUTE_FIXES = {
    "PRODUCTION": {
        "pin": ("mid", "PRODUCTION_SW07", "PRODUCTION_SW08"),    # bottom of the hall
        "sweep": [
            "PRODUCTION_SW01", "PRODUCTION_SW02", "PRODUCTION_SW03", "PRODUCTION_SW04",   # 1-4 up the west side
            ("at", 7.6, 54.9),                                 # 5: north of the west belt row's end
            "PRODUCTION_SW05",                                 # 6 (was 5)
            ("mid", "PRODUCTION_SW01", "PRODUCTION_SW07"),     # 7: back down, between old 1 and 7
            "PRODUCTION_SW07",                                 # 8 (was 7)
            "PRODUCTION_SW06",                                 # 9 (was 6)
            ("mid", "PRODUCTION_SW05", "PRODUCTION_SW11"),     # 10: top, between old 5 and 11
            ("at", 23.6, 56.5),                                # 11: north of the east belt row's end
            "PRODUCTION_SW11",                                 # 12 (was 11)
            "PRODUCTION_SW10",                                 # 13 (was 10)
            "PRODUCTION_SW09",                                 # 14 (was 9)
            "PRODUCTION_SW08",                                 # 15 (was 8) -- then back to the pin
        ],
    },
    "WAREHOUSE": {
        "pin": "WAREHOUSE_SW03",              # quick-survey stop = the sweep's point 3 (user, 2026-10-08)
        "sweep": ["WAREHOUSE_SW01", "WAREHOUSE_SW02", "WAREHOUSE_SW03", "WAREHOUSE_SW04", "WAREHOUSE_SW05"],
    },
    "SHIPPING": {
        "pin": ("at", 86.6, 31.3),            # beside the lower forklift, clear of the belt's end
        "sweep": [                            # once around the sorting belt, never across it
            "SHIPPING_SW07", "SHIPPING_SW05", "SHIPPING_SW04", "SHIPPING_SW01",   # up the west side
            ("at", 87.1, 52.4),               # round the belt's north end
            "SHIPPING_SW02", "SHIPPING_SW03",                                     # down the east side
            "SHIPPING_SW06", "SHIPPING_SW09", "SHIPPING_SW08",                    # along the south end
        ],
    },
}
# extra named waypoints (not part of any sweep), same point specs
WAYPOINTS = {
    # inside Production's west door, south of the belt rows' ends (they stop at y 29.3 and
    # the door is beside the west row's last belt -- straight in/out goes under it)
    "PRODUCTION_WEST_DOOR": ("at", 5.0, 28.0),
}
# room-to-room legs that must detour through other stops (both quick_survey and full_survey)
TRANSIT = {
    ("HEAVY_STORES", "MACHINE_SHOP"): ["PRODUCTION_WEST_DOOR", "PRODUCTION"],   # not across Production
    ("PRODUCTION", "HEAVY_STORES"): ["PRODUCTION_WEST_DOOR"],
    ("HEAVY_STORES", "PRODUCTION"): ["PRODUCTION_WEST_DOOR"],
}


def apply_route_fixes(frame, clearance, locations, pins, sweeps):
    """ROUTE_FIXES above -> locations, pins, sweeps (in place)."""
    ok = np.argwhere(clearance >= MIN_CLEARANCE_M)

    def resolve(spec):
        if isinstance(spec, str):
            mx, my = locations[spec]["x"], locations[spec]["y"]
        elif spec[0] == "mid":
            _, a, b = spec
            mx = (locations[a]["x"] + locations[b]["x"]) / 2
            my = (locations[a]["y"] + locations[b]["y"]) / 2
        else:
            _, mx, my = spec
        col, row = (int(round(v)) for v in frame.map_to_px(mx, my))
        r, c = ok[np.argmin(np.hypot(ok[:, 0] - row, ok[:, 1] - col))]
        return frame.px_to_map(c, r)

    for name, spec in WAYPOINTS.items():
        x, y = resolve(spec)
        locations[name] = {"x": round(x, 3), "y": round(y, 3), "yaw": 0.0}
        pins[name] = tuple(int(round(v)) for v in frame.map_to_px(x, y))
    for room, fix in ROUTE_FIXES.items():
        if room not in locations:
            continue
        pin = resolve(fix["pin"])
        seq = [resolve(spec) for spec in fix["sweep"]]          # resolve before renaming anything
        for k in [k for k in locations if k.startswith(room + "_SW")]:
            del locations[k]
        locations[room] = {"x": round(pin[0], 3), "y": round(pin[1], 3), "yaw": 0.0}
        pins[room] = tuple(int(round(v)) for v in frame.map_to_px(*pin))
        names = []
        for k, (x, y) in enumerate(seq, 1):
            locations[f"{room}_SW{k:02d}"] = {"x": round(x, 3), "y": round(y, 3), "yaw": 0.0}
            names.append(f"{room}_SW{k:02d}")
        sweeps[room] = [room] + names + [room]
        print(f"route fixes: {room} pin -> ({pin[0]:.2f}, {pin[1]:.2f}); sweep re-ordered, {len(names)} points")


def with_transit(stops):
    """Insert TRANSIT detours between consecutive stops."""
    out = stops[:1]
    for a, b in zip(stops, stops[1:]):
        out += TRANSIT.get((a, b), []) + [b]
    return out


def write_json(path, locations, courses):
    with open(path, "w") as f:
        f.write("{\n")
        for k, v in locations.items():
            f.write(f'  "{k}": {{"x": {v["x"]}, "y": {v["y"]}, "yaw": {v["yaw"]}}},\n')
        f.write('  "courses": {\n')
        names = list(courses)
        for i, n in enumerate(names):
            f.write(f'    "{n}": {json.dumps(courses[n])}' + (",\n" if i < len(names) - 1 else "\n"))
        f.write("  }\n}\n")


def main(map_yaml):
    frame = MapFrame(map_yaml)
    walls = true_walls()
    occupied = ndimage.binary_dilation(frame.img < 50, iterations=2)          # mapped walls, a bit thickened
    blocked = frame.img < 250                                                 # occupied or unknown
    clearance = ndimage.distance_transform_edt(~blocked) * frame.res          # metres to the nearest blocked cell

    locations, pins, sweeps = {}, {}, {}
    print(f"{'room':22s} {'shift (m)':>14s} {'fit':>5s}   pin (map frame)      clear  sweep pts")
    for room in gen.ROOMS:
        name, cx, y0, w, d, _ = room
        label = ROOM_NAMES[name]
        dcol, drow, fit = align_room(frame, room, walls, occupied)

        # pin: most open spot near the middle of the aligned room (1 m in from the walls)
        c0, r0, c1, r1 = frame.world_rect_px(cx - w / 2 + 1, y0 + 1, cx + w / 2 - 1, y0 + d - 1)
        c0, c1, r0, r1 = c0 + dcol, c1 + dcol, r0 + drow, r1 + drow
        sub = clearance[r0:r1 + 1, c0:c1 + 1]
        cc, cr = frame.map_to_px(*frame.world_to_map(cx, y0 + d / 2))
        cc, cr = cc + dcol, cr + drow
        rr, ccs = np.mgrid[r0:r1 + 1, c0:c1 + 1]
        dist_to_centre = np.hypot(rr - cr, ccs - cc) * frame.res
        objective = np.where(sub >= MIN_CLEARANCE_M, np.minimum(sub, 3.0) - 0.15 * dist_to_centre, -1e9)
        br, bc = np.unravel_index(np.argmax(objective), objective.shape)
        if objective[br, bc] < -1e8:
            print(f"{name:22s}  no spot with {MIN_CLEARANCE_M} m clearance -- skipped")
            continue
        pin = (c0 + bc, r0 + br)
        mx, my = frame.px_to_map(*pin)
        locations[label] = {"x": round(mx, 3), "y": round(my, 3), "yaw": 0.0}
        pins[label] = pin

        # sweep: points over the room's open floor (SWEEP_INSET_M in from the walls)
        i = SWEEP_INSET_M
        s0, q0, s1, q1 = frame.world_rect_px(cx - w / 2 + i, y0 + i, cx + w / 2 - i, y0 + d - i)
        pts = sweep_points(frame, clearance, (s0 + dcol, q0 + drow, s1 + dcol, q1 + drow), pin, w * d)
        names = []
        for k, (pc, pr) in enumerate(pts, 1):
            sx, sy = frame.px_to_map(pc, pr)
            locations[f"{label}_SW{k:02d}"] = {"x": round(sx, 3), "y": round(sy, 3), "yaw": 0.0}
            names.append(f"{label}_SW{k:02d}")
        sweeps[label] = [label] + names + [label]
        print(f"{name:22s} ({dcol * frame.res:+5.2f},{-drow * frame.res:+5.2f}) {fit:5.2f}   "
              f"({mx:7.2f}, {my:7.2f})   {sub[br, bc]:.1f} m  {len(names):3d}")

    # START: the spawn point is the map origin (where SLAM began)
    locations["START"] = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    pins["START"] = tuple(int(v) for v in frame.map_to_px(0.0, 0.0))

    apply_route_fixes(frame, clearance, locations, pins, sweeps)

    quick = [n for n in SURVEY if n in locations]
    courses = {"quick_survey": with_transit(quick)}
    for room in quick:
        if room in sweeps:
            courses[f"sweep_{room.lower()}"] = sweeps[room]
    full = []
    for room in quick:
        if room in sweeps:
            full += sweeps[room]
    courses["full_survey"] = with_transit(full + ["START"])

    write_json(OUT_JSON, locations, courses)
    print(f"\nwrote {OUT_JSON}: {len(locations)} locations; quick_survey {len(courses['quick_survey'])} stops, "
          f"{len(sweeps)} room sweeps, full_survey {len(courses['full_survey'])} stops")

    # preview: pins, sweep points and each sweep's order (straight lines; real routes: draw_survey_routes.py)
    img = Image.open(frame.img_path).convert("RGB")
    dr = ImageDraw.Draw(img)
    for room, seq in sweeps.items():
        pts = [pins[room]] + [frame.map_to_px(locations[n]["x"], locations[n]["y"]) for n in seq[1:-1]] + [pins[room]]
        dr.line(pts, fill=(40, 160, 90), width=3)
        for (pc, pr) in pts[1:-1]:
            dr.ellipse([pc - 6, pr - 6, pc + 6, pr + 6], fill=(40, 160, 90))
    for label, (pc, pr) in pins.items():
        dr.ellipse([pc - 10, pr - 10, pc + 10, pr + 10], fill=(230, 30, 30))
        dr.text((pc + 12, pr - 7), label, fill=(200, 0, 0))
    out_png = os.path.splitext(frame.img_path)[0] + "_locations.png"
    img.save(out_png)
    print(f"preview: {out_png}")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(os.path.expanduser(sys.argv[1]))

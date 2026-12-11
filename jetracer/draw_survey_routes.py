#!/usr/bin/env python3
"""Draw the factory with every named location and the routes the robot
actually takes on a course, as an image.

    python3 draw_survey_routes.py [map.yaml] [locations.json] [course]
    (defaults: factory_with_objects01.yaml, locations_factory.json, quick_survey;
     other courses: full_survey, sweep_<room>)

Each leg is planned with the navigation stack's own A* (same inflation as
a_star_planner.py) and smoothed with the same smooth_path_generation the
planner applies before DWA follows it -- so the lines are the real routes,
not straight lines between pins.

Conveyor belts (factory_obstacles.py: real footprints from the scene layout --
the map itself only shows their legs) are drawn as blue boxes; any leg whose
path passes under a belt is listed in the legend in red and its belt outlined
in red. Below the full map, close-ups of the conveyor rooms show each leg at
3x the scale, numbered like RViz (sweep points by their order in the sweep).

Writes <map>_<course>_routes.png next to the map.
"""

import colorsys
import json
import math
import os
import sys
import time

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.expanduser("~/tts_robot/ttsnav_ws/src/jetracer_navigation"))
from jetracer_navigation.a_star import AStarImplementation               # noqa: E402
from jetracer_navigation.primitives import PixelCoords                   # noqa: E402
from jetracer_navigation.utils import smooth_path_generation             # noqa: E402

from factory_obstacles import conveyor_rects, path_hits                  # noqa: E402

INFLATION = 12          # px, as in a_star_planner.py
CAR_HALF_WIDTH = 0.15   # m; a path this close to a belt counts as going under it
SCALE = 0.5             # output image scale (the map is ~2400 px wide)


def font(size):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
              "/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def main(map_yaml, loc_file, course):
    meta = yaml.safe_load(open(map_yaml))
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    img_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), meta["image"])
    raw = np.array(Image.open(img_path))
    H = raw.shape[0]
    grid = np.flipud(raw)                                  # /map orientation: row 0 = bottom
    binary = (grid < 250).astype(np.uint8)                 # occupied + unknown are blocked

    locs = json.load(open(loc_file))
    stops = ["START"] + locs["courses"][course]

    def to_px(name):
        return PixelCoords(int((locs[name]["x"] - ox) / res), int((locs[name]["y"] - oy) / res))

    belts = conveyor_rects(map_yaml)
    legs, crossings = [], []
    for a, b in zip(stops, stops[1:]):
        t0 = time.time()
        planner = AStarImplementation(binary, to_px(a), to_px(b), goal_threshold=3, inflation_radius=INFLATION)
        path, _ = planner.plan()
        if not path:
            print(f"  {a} -> {b}: NO PATH")
            legs.append((a, b, None, 0.0))
            crossings.append(set())
            continue
        smooth = smooth_path_generation(path, occupancy_map=planner.inflated_obstacle_map) or path
        pts = [(n.coords.x_, n.coords.y_) for n in smooth]
        length = sum(math.dist(p, q) for p, q in zip(pts, pts[1:])) * res
        legs.append((a, b, pts, length))
        hits = path_hits([(x * res + ox, y * res + oy) for x, y in pts], belts, CAR_HALF_WIDTH)
        crossings.append(hits)
        flag = f"  UNDER BELT {sorted(belts[h][1] for h in hits)}" if hits else ""
        print(f"  {a:>13s} -> {b:<13s} {length:6.1f} m  ({time.time() - t0:.1f} s){flag}", flush=True)

    # --- draw ---------------------------------------------------------------
    base = Image.open(img_path).convert("RGB")
    base = Image.eval(base, lambda v: int(150 + v * 105 / 255))      # fade the map so routes stand out
    W, Hs = int(base.width * SCALE), int(base.height * SCALE)
    MARGIN, PANEL = 40, 470                                          # room for edge labels + a legend panel
    img = Image.new("RGB", (W + 2 * MARGIN + PANEL, Hs + 2 * MARGIN), (235, 235, 235))
    img.paste(base.resize((W, Hs), Image.LANCZOS), (MARGIN, MARGIN))
    d = ImageDraw.Draw(img, "RGBA")

    def img_xy(px, py):                                              # /map pixel -> image pixel
        return MARGIN + px * SCALE, MARGIN + (H - 1 - py) * SCALE

    # colour per leg for short courses; per room for long ones (room sweeps)
    def room_of(stop):
        return stop.split("_SW")[0]

    by_room = len(legs) > 20
    groups = list(dict.fromkeys(room_of(b) for _, b, _, _ in legs)) if by_room else list(range(len(legs)))
    n = len(groups)

    def colour(k):
        r, g, bl = colorsys.hsv_to_rgb(k / n * 0.85, 0.85, 0.85)
        return int(r * 255), int(g * 255), int(bl * 255)

    hit_belts = set().union(*crossings) if crossings else set()

    def draw_belts(d, to_xy):
        for k, (_, _, (bx0, by0, bx1, by1)) in enumerate(belts):
            p, q = to_xy((bx0 - ox) / res, (by1 - oy) / res), to_xy((bx1 - ox) / res, (by0 - oy) / res)
            d.rectangle([p, q], fill=(60, 130, 255, 110),
                        outline=(230, 0, 0, 255) if k in hit_belts else (30, 80, 220, 255), width=3 if k in hit_belts else 1)

    draw_belts(d, img_xy)
    for i, (a, b, pts, _) in enumerate(legs):
        if not pts:
            continue
        color = colour(groups.index(room_of(b)) if by_room else i)
        xy = [img_xy(*p) for p in pts]
        d.line(xy, fill=color, width=4 if by_room else 5, joint="curve")
        if not by_room:                                              # leg number halfway along it
            mid = xy[len(xy) // 2]
            d.ellipse([mid[0] - 13, mid[1] - 13, mid[0] + 13, mid[1] + 13], fill=color, outline=(255, 255, 255), width=2)
            d.text(mid, str(i + 1), fill=(255, 255, 255), font=font(15), anchor="mm")

    f_label = font(18)
    for name, v in locs.items():
        if name == "courses":
            continue
        x, y = img_xy((v["x"] - ox) / res, (v["y"] - oy) / res)
        if "_SW" in name:                                            # sweep point: small dot, no label
            d.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(30, 30, 30), outline=(255, 255, 255), width=1)
            continue
        d.ellipse([x - 9, y - 9, x + 9, y + 9], fill=(220, 20, 20), outline=(255, 255, 255), width=2)
        tw = d.textlength(name, font=f_label)
        d.rectangle([x + 12, y - 12, x + 18 + tw, y + 12], fill=(255, 255, 255, 220))
        d.text((x + 15, y), name, fill=(20, 20, 20), font=f_label, anchor="lm")

    # legend
    total = sum(l[3] for l in legs)
    failed = sum(1 for l in legs if not l[2])
    head = f"{course}: {len(legs)} legs, {total:.0f} m" + (f", {failed} NO PATH" if failed else "")
    crossing_lines = [f"UNDER A BELT: {legs[i][0]} -> {legs[i][1]}" for i, h in enumerate(crossings) if h]
    belt_line = (f"{len(crossing_lines)} leg(s) pass under a conveyor (red):" if crossing_lines
                 else "no leg passes under a conveyor (blue boxes = belts)")
    if by_room:
        rows = []
        for gname in groups:
            ls = [l for l in legs if room_of(l[1]) == gname]
            rows.append(f"{gname}: {len(ls)} legs, {sum(l[3] for l in ls):.0f} m")
        lines = [head, belt_line] + crossing_lines + ["(colour = room being swept; dots = sweep points)"] + rows
        swatch_from = 3 + len(crossing_lines)
    else:
        lines = [head, belt_line] + crossing_lines + [
            f"{i + 1:2d}. {a} -> {b}  {ln:5.1f} m" + ("  UNDER BELT" if crossings[i] else "") if pts
            else f"{i + 1:2d}. {a} -> {b}  NO PATH" for i, (a, b, pts, ln) in enumerate(legs)]
        swatch_from = 2 + len(crossing_lines)
    f_leg = font(15)
    box_w = max(max(d.textlength(t, font=f_leg) for t in lines) + 50, PANEL - 30)
    box_h = 22 * len(lines) + 16
    x0, y0 = W + 2 * MARGIN + 10, MARGIN
    if x0 + box_w + 10 > img.width:                                  # long stop names: widen the canvas
        wider = Image.new("RGB", (int(x0 + box_w + 10), img.height), (235, 235, 235))
        wider.paste(img, (0, 0))
        img = wider
        d = ImageDraw.Draw(img, "RGBA")
    d.rectangle([x0, y0, x0 + box_w, y0 + box_h], fill=(255, 255, 255), outline=(60, 60, 60), width=2)
    for k, t in enumerate(lines):
        if k >= swatch_from:
            d.rectangle([x0 + 10, y0 + 12 + 22 * k, x0 + 26, y0 + 24 + 22 * k], fill=colour(k - swatch_from))
        red = t.startswith("UNDER A BELT") or t.endswith("UNDER BELT")
        d.text((x0 + (32 if k >= swatch_from else 10), y0 + 10 + 22 * k), t,
               fill=(210, 0, 0) if red else (20, 20, 20), font=f_leg)
    d.text((MARGIN, 10), "map frame = the robot's start pose (scene: up = west, right = north)",
           fill=(60, 60, 60), font=f_leg)

    img = add_conveyor_closeups(img, base_raw=Image.open(img_path).convert("RGB"), H=H, res=res, ox=ox, oy=oy,
                                belts=belts, hit_belts=hit_belts, legs=legs, crossings=crossings, locs=locs,
                                colour=lambda i, b: colour(groups.index(room_of(b)) if by_room else i),
                                by_room=by_room, draw_belts=draw_belts)
    out = os.path.splitext(img_path)[0] + f"_{course}_routes.png"
    img.save(out)
    print(f"total {total:.0f} m -> {out}")


def add_conveyor_closeups(img, base_raw, H, res, ox, oy, belts, hit_belts, legs, crossings, locs, colour,
                          by_room, draw_belts, scale=1.5, gap=30):
    """Append a row of close-ups (one per room with conveyors) under img."""
    rooms = list(dict.fromkeys(r for r, _, _ in belts))
    tiles = []
    for room in rooms:
        xs = [v for _, _, rc in belts if _ == room for v in (rc[0], rc[2])]
        ys = [v for r, _, rc in belts if r == room for v in (rc[1], rc[3])]
        for name, v in locs.items():                 # include the room's pin and sweep points
            if name != "courses" and (name == room or name.startswith(room + "_SW")):
                xs.append(v["x"]); ys.append(v["y"])
        x0, x1, y0, y1 = min(xs) - 4, max(xs) + 4, min(ys) - 4, max(ys) + 4
        c0, c1 = int((x0 - ox) / res), int((x1 - ox) / res)
        r0, r1 = H - 1 - int((y1 - oy) / res), H - 1 - int((y0 - oy) / res)
        tile = base_raw.crop((c0, r0, c1, r1))
        tile = Image.eval(tile, lambda v: int(150 + v * 105 / 255))
        tile = tile.resize((int(tile.width * scale), int(tile.height * scale)), Image.LANCZOS)
        d = ImageDraw.Draw(tile, "RGBA")

        def to_xy(px, py, c0=c0, r0=r0):
            return (px - c0) * scale, (H - 1 - py - r0) * scale

        draw_belts(d, to_xy)
        for i, (a, b, pts, _) in enumerate(legs):
            if pts:
                d.line([to_xy(*p) for p in pts], fill=colour(i, b) + (255,), width=4, joint="curve")
        for i, (a, b, pts, _) in enumerate(legs):            # leg numbers (quick) on top of the lines
            if pts and not by_room:
                xy = [to_xy(*p) for p in pts]
                mx, my = xy[len(xy) // 2]
                if 0 <= mx < tile.width and 0 <= my < tile.height:
                    d.ellipse([mx - 13, my - 13, mx + 13, my + 13], fill=colour(i, b), outline=(255, 255, 255), width=2)
                    d.text((mx, my), str(i + 1), fill=(255, 255, 255), font=font(15), anchor="mm")
        for name, v in locs.items():
            if name == "courses":
                continue
            x, y = to_xy((v["x"] - ox) / res, (v["y"] - oy) / res)
            if not (0 <= x < tile.width and 0 <= y < tile.height):
                continue
            if "_SW" in name:                                   # numbered like RViz: order in the sweep
                k = int(name.rsplit("_SW", 1)[1])
                d.ellipse([x - 11, y - 11, x + 11, y + 11], fill=(25, 25, 25), outline=(255, 255, 255), width=1)
                d.text((x, y), str(k), fill=(255, 255, 255), font=font(13), anchor="mm")
            else:
                d.ellipse([x - 11, y - 11, x + 11, y + 11], fill=(220, 20, 20), outline=(255, 255, 255), width=2)
                d.text((x + 15, y), name, fill=(150, 0, 0), font=font(17), anchor="lm")
        n_hit = sum(1 for i, h in enumerate(crossings) if h and any(belts[k][0] == room for k in h))
        title = [room, f"{n_hit} leg(s) UNDER A BELT" if n_hit else "clear of belts"]
        tw = max(d.textlength(t, font=font(20)) for t in title)
        d.rectangle([0, 0, tw + 16, 56], fill=(255, 255, 255, 235))
        d.text((8, 4), title[0], fill=(20, 20, 20), font=font(20))
        d.text((8, 30), title[1], fill=(200, 0, 0) if n_hit else (20, 110, 20), font=font(20))
        tiles.append(tile)
    if not tiles:
        return img
    row_w = sum(t.width for t in tiles) + gap * (len(tiles) + 1)
    row_h = max(t.height for t in tiles) + 2 * gap
    out = Image.new("RGB", (max(img.width, row_w), img.height + row_h), (235, 235, 235))
    out.paste(img, (0, 0))
    x = gap
    for t in tiles:
        out.paste(t, (x, img.height + gap))
        x += t.width + gap
    return out


if __name__ == "__main__":
    args = sys.argv[1:]
    map_yaml = os.path.expanduser(args[0] if len(args) > 0 else "~/tts_robot/maps/factory_with_objects01.yaml")
    loc_file = os.path.expanduser(args[1] if len(args) > 1 else
                                  "~/tts_robot/ttsnav_ws/src/jetracer_navigation/config/locations_factory.json")
    course = args[2] if len(args) > 2 else "quick_survey"
    main(map_yaml, loc_file, course)

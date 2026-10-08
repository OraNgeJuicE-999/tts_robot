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

INFLATION = 12          # px, as in a_star_planner.py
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

    legs = []
    for a, b in zip(stops, stops[1:]):
        t0 = time.time()
        planner = AStarImplementation(binary, to_px(a), to_px(b), goal_threshold=3, inflation_radius=INFLATION)
        path, _ = planner.plan()
        if not path:
            print(f"  {a} -> {b}: NO PATH")
            legs.append((a, b, None, 0.0))
            continue
        smooth = smooth_path_generation(path, occupancy_map=planner.inflated_obstacle_map) or path
        pts = [(n.coords.x_, n.coords.y_) for n in smooth]
        length = sum(math.dist(p, q) for p, q in zip(pts, pts[1:])) * res
        legs.append((a, b, pts, length))
        print(f"  {a:>13s} -> {b:<13s} {length:6.1f} m  ({time.time() - t0:.1f} s)", flush=True)

    # --- draw ---------------------------------------------------------------
    base = Image.open(img_path).convert("RGB")
    base = Image.eval(base, lambda v: int(150 + v * 105 / 255))      # fade the map so routes stand out
    W, Hs = int(base.width * SCALE), int(base.height * SCALE)
    MARGIN, PANEL = 40, 470                                          # room for edge labels + a legend panel
    img = Image.new("RGB", (W + 2 * MARGIN + PANEL, Hs + 2 * MARGIN), (235, 235, 235))
    img.paste(base.resize((W, Hs), Image.LANCZOS), (MARGIN, MARGIN))
    d = ImageDraw.Draw(img)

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
    if by_room:
        rows = []
        for gname in groups:
            ls = [l for l in legs if room_of(l[1]) == gname]
            rows.append(f"{gname}: {len(ls)} legs, {sum(l[3] for l in ls):.0f} m")
        lines = [head, "(colour = room being swept; dots = sweep points)"] + rows
        swatch_from = 2
    else:
        lines = [head] + [f"{i + 1:2d}. {a} -> {b}  {ln:5.1f} m" if pts else f"{i + 1:2d}. {a} -> {b}  NO PATH"
                          for i, (a, b, pts, ln) in enumerate(legs)]
        swatch_from = 1
    f_leg = font(15)
    box_w = max(max(d.textlength(t, font=f_leg) for t in lines) + 50, PANEL - 30)
    box_h = 22 * len(lines) + 16
    x0, y0 = W + 2 * MARGIN + 10, MARGIN
    d.rectangle([x0, y0, x0 + box_w, y0 + box_h], fill=(255, 255, 255), outline=(60, 60, 60), width=2)
    for k, t in enumerate(lines):
        if k >= swatch_from:
            d.rectangle([x0 + 10, y0 + 12 + 22 * k, x0 + 26, y0 + 24 + 22 * k], fill=colour(k - swatch_from))
        d.text((x0 + (32 if k >= swatch_from else 10), y0 + 10 + 22 * k), t, fill=(20, 20, 20), font=f_leg)
    d.text((MARGIN, 10), "map frame = the robot's start pose (scene: up = west, right = north)",
           fill=(60, 60, 60), font=f_leg)

    out = os.path.splitext(img_path)[0] + f"_{course}_routes.png"
    img.save(out)
    print(f"total {total:.0f} m -> {out}")


if __name__ == "__main__":
    args = sys.argv[1:]
    map_yaml = os.path.expanduser(args[0] if len(args) > 0 else "~/tts_robot/maps/factory_with_objects01.yaml")
    loc_file = os.path.expanduser(args[1] if len(args) > 1 else
                                  "~/tts_robot/ttsnav_ws/src/jetracer_navigation/config/locations_factory.json")
    course = args[2] if len(args) > 2 else "quick_survey"
    main(map_yaml, loc_file, course)

#!/usr/bin/env python3
"""Which room (or hallway) of the factory is the robot in right now?

    python3 where_am_i.py                 # robot pose from /amcl_pose (falls back to TF map->base_link)
    python3 where_am_i.py --watch         # keep printing whenever the room changes
    python3 where_am_i.py --xy 12.3 -4.0  # classify a map-frame point, no ROS needed
    python3 where_am_i.py --draw out.png  # draw the boundaries on the map to check them
    python3 where_am_i.py --rebuild       # recompute the boundaries (after a new map)

Boundaries are in the SLAM map frame. Each room is the generator's room
rectangle (build_factory_usda.ROOMS), shifted onto the map by the same
per-room wall fit make_factory_locations.py uses for the location pins; each
hallway is its corridor rectangle (CORRIDORS, DOOR_W wide), shifted by the
mean fit of the two rooms it joins. They are cached in
room_boundaries_<map>.json next to the map and rebuilt when the map changes.
"""

import argparse
import json
import math
import os
import sys

DEFAULT_MAP = os.path.expanduser("~/tts_robot/maps/factory_with_objects01.yaml")
NEAR_M = 1.5   # a point this close outside a region still counts as in it: the SLAM map is drawn
               # ~1-2 deg rotated in places, so room corners poke past the straight rectangles


# ---- boundaries ---------------------------------------------------------------------
def build_regions(map_yaml):
    import contextlib
    import io
    from scipy import ndimage
    with contextlib.redirect_stdout(io.StringIO()):
        import make_factory_locations as mfl
    gen = mfl.gen
    frame = mfl.MapFrame(map_yaml)
    walls = mfl.true_walls()
    occupied = ndimage.binary_dilation(frame.img < 50, iterations=2)

    def to_map(wx0, wy0, wx1, wy1, shift):
        dx, dy = shift
        (ax, ay), (bx, by) = frame.world_to_map(wx0, wy0), frame.world_to_map(wx1, wy1)
        return [round(min(ax, bx) + dx, 3), round(min(ay, by) + dy, 3),
                round(max(ax, bx) + dx, 3), round(max(ay, by) + dy, 3)]

    regions, shifts, letters = [], {}, {}
    for room in gen.ROOMS:
        name, cx, y0, w, d, _ = room
        dcol, drow, _ = mfl.align_room(frame, room, walls, occupied)
        shifts[name] = (dcol * frame.res, -drow * frame.res)       # image rows grow downwards
        letter = name.split("_")[1]                                 # Hall_A_Assembly -> A
        label = mfl.ROOM_NAMES[name]
        letters[name] = (letter, label.replace("_", " ").title())
        regions.append({"kind": "room", "name": f"Hall {letter} - {letters[name][1]}", "id": label,
                        "rect": to_map(cx - w / 2, y0, cx + w / 2, y0 + d, shifts[name])})

    eps = 1e-6
    for cname, axis, at, a, b, dead_end in gen.CORRIDORS:
        ends = []
        for end in (a, b):
            for name, cx, y0, w, d, _ in gen.ROOMS:
                if axis == "y" and cx - w / 2 <= at <= cx + w / 2 and (abs(end - y0) < eps or abs(end - y0 - d) < eps):
                    ends.append(name)
                if axis == "x" and y0 <= at <= y0 + d and (abs(end - cx + w / 2) < eps or abs(end - cx - w / 2) < eps):
                    ends.append(name)
        if len(ends) != 2:
            sys.exit(f"{cname}: expected 2 rooms at its ends, found {ends}")
        shift = tuple(sum(shifts[n][i] for n in ends) / 2 for i in (0, 1))
        h = gen.DOOR_W / 2
        world = (at - h, a, at + h, b) if axis == "y" else (a, at - h, b, at + h)
        (la, na), (lb, nb) = letters[ends[0]], letters[ends[1]]
        if dead_end:
            # walled off in the middle: each half is a dead end reachable from one room only
            mid = (a + b) / 2
            halves = ((at - h, a, at + h, mid), (at - h, mid, at + h, b)) if axis == "y" else \
                     ((a, at - h, mid, at + h), (mid, at - h, b, at + h))
            for half, (l, n), (lo, no) in zip(halves, (letters[ends[0]], letters[ends[1]]),
                                              (letters[ends[1]], letters[ends[0]])):
                regions.append({"kind": "hallway", "id": cname,
                                "name": f"Dead-end hallway off {l} ({n}), walled off towards {lo} ({no})",
                                "rect": to_map(*half, shift)})
        else:
            regions.append({"kind": "hallway", "id": cname,
                            "name": f"Hallway between {la} ({na}) and {lb} ({nb})",
                            "rect": to_map(*world, shift)})
    return regions


def load_regions(map_yaml, rebuild=False):
    map_yaml = os.path.abspath(os.path.expanduser(map_yaml))
    stem = os.path.splitext(os.path.basename(map_yaml))[0]
    cache = os.path.join(os.path.dirname(map_yaml), f"room_boundaries_{stem}.json")
    if not rebuild and os.path.exists(cache) and os.path.getmtime(cache) >= os.path.getmtime(map_yaml):
        with open(cache) as f:
            return json.load(f)["regions"]
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    regions = build_regions(map_yaml)
    with open(cache, "w") as f:
        json.dump({"map": map_yaml, "frame": "map", "regions": regions}, f, indent=1)
    print(f"(boundaries saved to {cache})", file=sys.stderr)
    return regions


# ---- lookup ---------------------------------------------------------------------------
def rect_distance(x, y, rect):
    x0, y0, x1, y1 = rect
    return math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1))


def locate(x, y, regions):
    """-> (region or None, inside: bool). Hallways win over rooms where they touch
    (a corridor's end sits on the room wall), so a doorway reads as the hallway."""
    inside = [r for r in regions if rect_distance(x, y, r["rect"]) == 0]
    if inside:
        inside.sort(key=lambda r: r["kind"] != "hallway")
        return inside[0], True
    nearest = min(regions, key=lambda r: rect_distance(x, y, r["rect"]))
    if rect_distance(x, y, nearest["rect"]) <= NEAR_M:
        return nearest, False
    return None, False


def describe(x, y, regions):
    region, inside = locate(x, y, regions)
    if region is None:
        return "Outside every room and hallway"
    return region["name"]


# ---- robot pose -----------------------------------------------------------------------
class PoseReader:
    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from tf2_ros import Buffer, TransformListener
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node("where_am_i")
        self.pose = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, qos)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self.node)

    def _on_pose(self, msg):
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def read(self, timeout=3.0):
        """Current (x, y) in the map frame: TF map->base_link (always fresh) if
        available, else the last /amcl_pose."""
        import time
        end = time.time() + timeout
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            try:
                t = self.tf.lookup_transform("map", "base_link", self.rclpy.time.Time())
                return t.transform.translation.x, t.transform.translation.y, "tf"
            except Exception:
                pass
            if self.pose is not None and time.time() > end - timeout / 2:
                return (*self.pose, "amcl_pose")
        if self.pose is not None:
            return (*self.pose, "amcl_pose")
        return None

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


# ---- drawing --------------------------------------------------------------------------
def draw(map_yaml, regions, out, point=None):
    import yaml
    from PIL import Image, ImageDraw
    meta = yaml.safe_load(open(os.path.expanduser(map_yaml)))
    img = Image.open(os.path.join(os.path.dirname(os.path.expanduser(map_yaml)), meta["image"])).convert("RGB")
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    H = img.height

    def px(x, y):
        return (x - ox) / res, H - 1 - (y - oy) / res
    scale = 2
    img = img.resize((img.width * scale, img.height * scale), Image.NEAREST)
    d = ImageDraw.Draw(img, "RGBA")
    for r in regions:
        x0, y0, x1, y1 = r["rect"]
        (a, b), (c, e) = px(x0, y1), px(x1, y0)
        room = r["kind"] == "room"
        d.rectangle([a * scale, b * scale, c * scale, e * scale],
                    fill=(40, 120, 255, 40) if room else (255, 150, 0, 70),
                    outline=(20, 80, 220, 255) if room else (230, 110, 0, 255), width=2)
        label = r["name"].split(" - ")[-1] if room else r["id"].replace("Hallway_", "").replace("CrossHallway_", "X_")
        d.text(((a + c) / 2 * scale - 3 * len(label), (b + e) / 2 * scale - 5), label, fill=(0, 0, 0, 255))
    if point:
        cx, cy = px(*point)
        d.ellipse([cx * scale - 6, cy * scale - 6, cx * scale + 6, cy * scale + 6], fill=(220, 0, 0, 255))
    img.save(out)
    print(f"drew {len(regions)} regions -> {out}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--map", default=DEFAULT_MAP, help="SLAM map yaml (default: factory_with_objects01)")
    p.add_argument("--xy", nargs=2, type=float, metavar=("X", "Y"), help="classify this map-frame point instead")
    p.add_argument("--watch", action="store_true", help="keep running, print each time the room changes")
    p.add_argument("--draw", metavar="PNG", help="draw the boundaries on the map")
    p.add_argument("--rebuild", action="store_true", help="recompute boundaries instead of using the cache")
    args = p.parse_args()

    regions = load_regions(args.map, args.rebuild)

    if args.draw:
        draw(args.map, regions, args.draw, tuple(args.xy) if args.xy else None)
    if args.xy:
        print(describe(*args.xy, regions))
        return 0
    if args.draw:
        return 0

    reader = PoseReader()
    try:
        if not args.watch:
            pose = reader.read()
            if pose is None:
                print("No robot pose (no /amcl_pose or map->base_link TF) -- is the nav stack running?")
                return 1
            x, y, src = pose
            print(f"{describe(x, y, regions)}   [map ({x:.2f}, {y:.2f}) from {src}]")
            return 0
        import time
        last = None
        while True:
            pose = reader.read()
            if pose:
                where = describe(pose[0], pose[1], regions)
                if where != last:
                    print(f"{time.strftime('%H:%M:%S')}  {where}   [map ({pose[0]:.2f}, {pose[1]:.2f})]", flush=True)
                    last = where
            time.sleep(0.5)
    except KeyboardInterrupt:
        return 0
    finally:
        reader.close()


if __name__ == "__main__":
    sys.exit(main())

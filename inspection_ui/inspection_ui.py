#!/usr/bin/env python3
"""Room inspection demo: web UI + factory car + VLM (through dog-client).

    source /opt/ros/jazzy/setup.bash
    python3 inspection_ui.py            # then open http://127.0.0.1:8095

The page asks how many rooms to inspect and which ones (typed names, e.g.
"warehouse"), and sends "inspect warehouse and office" to dog-client
(http://127.0.0.1:8090), whose AI server parses it into an ordered list of
room IDs. dog-client then hands out one room at a time, and this program is
its control + camera program (docs/http-integration.md in dog-client):

  control: poll /bridge/v1/commands/next; for a room, drive the whole room
           sweep (pin -> every sweep point -> pin, the sweep_<room> course of
           locations_factory.json, with the TRANSIT detours between rooms),
           then report "arrived". dog-client waits for the frames' analyses
           and hands out the next room. After the last room the car drives
           back to START.
  camera:  every capture interval while the car is inside the room being
           inspected, upload the /rgb frame; those frames are the VLM's input.
           Each frame's analysis is polled and shown next to it.

The car is driven with goal_bridge's single-goal "navigate" command, one stop
at a time, so this program always knows where it is in the route.
"""

import argparse
import contextlib
import io
import json
import math
import os
import sys
import threading
import time
import uuid
from collections import OrderedDict
from datetime import datetime, timezone

import httpx
import numpy as np
import rclpy
import uvicorn
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, JSONResponse, Response
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from PIL import Image as PILImage
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import Log
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from recorder import AutoStop, Recorder  # noqa: E402

HOME = os.path.expanduser("~")
LOCATIONS = f"{HOME}/tts_robot/ttsnav_ws/install/jetracer_navigation/share/jetracer_navigation/config/locations_factory.json"
JETRACER = f"{HOME}/tts_robot/jetracer"
MAP_YAML = f"{HOME}/tts_robot/maps/factory_with_objects01.yaml"
STATIC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")

ROOMS = ["ASSEMBLY", "WAREHOUSE", "LOADING_BAY", "STORAGE", "OFFICE", "BREAK_ROOM", "MEDICAL",
         "MEETING", "PRODUCTION", "MACHINE_SHOP", "SHIPPING", "HEAVY_STORES"]

REACHED_M = 0.45          # this close to a stop counts as reached (covers A*'s goal == start case)
REACHED_TRUST_M = 1.2    # /goal_reached counts only this close to the stop (DWA goal tolerance is smaller)
PROGRESS_M = 0.3          # getting this much closer to the stop counts as progress
STUCK_S = 60.0            # no progress for this long -> skip the stop
LEG_TIMEOUT_S = 300.0     # hard cap per stop
MAX_FRAMES_KEPT = 200
PLAN_WAIT_S = 240.0       # A* is pure Python and handles one goal at a time: a cross-building
                          # leg takes up to ~60 s to plan. Never re-send a goal while it works.
PLAN_MATCH_M = 0.6        # a /plan ending this close to our stop is the answer to our goal
MAX_ESCAPES = 3           # per stop
ESCAPE_S = 25.0
A_STAR_PAD_PX = 11        # a_star_planner: 23x23 square dilation (inflation_radius 12)
CLEAR_EXTRA_PX = 6        # escape target this many px beyond the padding


class ClearSpots:
    """Nearest map point well outside A*'s obstacle padding, for getting the car out of it."""

    def __init__(self, map_yaml):
        import yaml
        from scipy import ndimage
        meta = yaml.safe_load(open(map_yaml))
        self.res, (self.ox, self.oy, _) = meta["resolution"], meta["origin"]
        img = np.array(PILImage.open(os.path.join(os.path.dirname(map_yaml), meta["image"])))
        self.H = img.shape[0]
        occupied = img < 100                                   # a_star_planner: occupancy >= 65
        cheb = ndimage.distance_transform_cdt(~occupied, metric="chessboard")
        ok = (cheb >= A_STAR_PAD_PX + CLEAR_EXTRA_PX) & (img > 250)
        _, idx = ndimage.distance_transform_edt(~ok, return_indices=True)
        self.idx = idx.astype(np.int32)
        self.cheb = cheb

    def in_padding(self, x, y):
        """True when A* would see the car's cell surrounded by padding (it cannot plan from there)."""
        col, row = int((x - self.ox) / self.res), self.H - 1 - int((y - self.oy) / self.res)
        if not (0 <= row < self.H and 0 <= col < self.cheb.shape[1]):
            return False
        return self.cheb[row, col] <= A_STAR_PAD_PX

    def nearest(self, x, y):
        col, row = int((x - self.ox) / self.res), self.H - 1 - int((y - self.oy) / self.res)
        if not (0 <= row < self.H and 0 <= col < self.idx.shape[2]):
            return None
        r, c = self.idx[0, row, col], self.idx[1, row, col]
        return self.ox + (c + 0.5) * self.res, self.oy + (self.H - 1 - r + 0.5) * self.res


def now_iso():
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def room_key(text):
    """'loading bay' / 'Loading_Bay' / ' warehouse ' -> 'LOADING_BAY' / 'WAREHOUSE'."""
    return "_".join(text.strip().upper().replace("-", " ").replace("_", " ").split())


LABEL_FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def stamp_label(img, text):
    """Burn a location banner into the top-left corner (in place). dog-client's image
    upload carries only the picture, so this is how the VLM learns where it was taken."""
    from PIL import ImageDraw, ImageFont
    size = max(16, img.height // 24)                 # 30 px on a 720p frame
    try:
        font = ImageFont.truetype(LABEL_FONT, size)
    except OSError:
        font = ImageFont.load_default()
    draw = ImageDraw.Draw(img, "RGBA")
    pad = size // 2
    x0, y0, x1, y1 = draw.textbbox((0, 0), text, font=font)
    w, h = x1 - x0, y1 - y0
    draw.rectangle([pad, pad, pad + w + 2 * pad, pad + h + 2 * pad], fill=(0, 0, 0, 170))
    draw.text((2 * pad - x0, 2 * pad - y0), text, font=font, fill=(255, 255, 255, 255))


# ---------------------------------------------------------------- ROS side
class CarNode(Node):
    def __init__(self):
        super().__init__("inspection_ui")
        self.command_pub = self.create_publisher(String, "/robot_command", 10)
        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        self.reached = threading.Event()
        self.create_subscription(Bool, "/goal_reached", self._on_reached, 10)
        self.plan_t = 0.0            # when the last non-empty /plan was seen ...
        self.plan_end = None         # ... and where it ends (tells whose goal it was)
        self.plan_fail_t = 0.0       # when a_star_planner last logged "No path found"
        self.idle = True             # no stop being driven: any plan A* still sends is stale
        self._own_stamp = None       # header stamp of the last plan we published ourselves
        self.create_subscription(Path, "/plan", self._on_plan, 10)
        self.create_subscription(Log, "/rosout", self._on_log, 100)
        self.create_subscription(Image, "/rgb", self._on_image, qos_profile_sensor_data)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        # Isaac Stop + Play restarts sim time at 0: tf2 then drops every new transform as
        # "old data" and keeps the pre-reset pose for good. Clear the buffer on a jump back.
        self._last_clock = None
        self.clock_wall = 0.0        # wall time of the last /clock (sim running?)
        self.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        self._img_lock = threading.Lock()
        self._img = None             # latest sensor_msgs/Image
        self._img_t = 0.0
        self._chase = None           # latest chase-camera image (display only, never sent to the VLM)
        self._chase_t = 0.0
        self.create_subscription(Image, "/chase_rgb", self._on_chase, qos_profile_sensor_data)
        self._birdseye = None        # latest bird's-eye image (display only)
        self._birdseye_t = 0.0
        self.create_subscription(Image, "/birdseye_rgb", self._on_birdseye, qos_profile_sensor_data)

    def _on_clock(self, msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self._last_clock is not None and t < self._last_clock - 1.0:
            self.tf.clear()
            self.get_logger().warning(f"sim time jumped back ({self._last_clock:.1f} -> {t:.1f} s): TF cleared")
        self._last_clock = t
        self.clock_wall = time.time()

    def sim_running(self):
        return time.time() - self.clock_wall < 5.0

    def _on_reached(self, msg):
        if msg.data:
            self.reached.set()

    def _on_plan(self, msg):
        if msg.poses:
            end = msg.poses[-1].pose.position
            self.plan_end, self.plan_t = (end.x, end.y), time.time()
            if self.idle and msg.header.stamp != self._own_stamp:
                # A* answering a goal from before a stop (it plans one goal at a time and
                # cannot be interrupted): cancel it so the car does not drive off by itself
                empty = Path()
                empty.header.frame_id = "map"
                self.plan_pub.publish(empty)

    def _on_log(self, msg):
        if msg.name == "a_star_planner" and ("No path found" in msg.msg or "empty path" in msg.msg):
            self.plan_fail_t = time.time()

    def _on_image(self, msg):
        with self._img_lock:
            self._img, self._img_t = msg, time.time()

    def _on_chase(self, msg):
        with self._img_lock:
            self._chase, self._chase_t = msg, time.time()

    def _on_birdseye(self, msg):
        with self._img_lock:
            self._birdseye, self._birdseye_t = msg, time.time()

    def pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def frame_jpeg(self, max_width=None, quality=85, max_age=2.0, label=None, source="rgb"):
        with self._img_lock:
            msg, t = {"chase": (self._chase, self._chase_t),
                      "birdseye": (self._birdseye, self._birdseye_t)}.get(source, (self._img, self._img_t))
        if msg is None or time.time() - t > max_age:
            return None
        ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(msg.encoding)
        if ch is None:
            return None
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
        arr = arr.reshape(msg.height, msg.width, ch)[:, :, :3]
        if msg.encoding.startswith("bgr"):
            arr = arr[:, :, ::-1]
        img = PILImage.fromarray(np.ascontiguousarray(arr))
        if max_width and img.width > max_width:
            img = img.resize((max_width, round(img.height * max_width / img.width)))
        if label:
            stamp_label(img, label)
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=quality)
        return buf.getvalue()

    def navigate(self, name):
        self.reached.clear()
        self.command_pub.publish(String(data=json.dumps(
            {"command_name": "navigate", "parameters": {"destination": name}})))

    def follow(self, points):
        """Hand DWA a straight path of our own (map frame), bypassing A*."""
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        (x0, y0), (x1, y1) = points
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.2) + 1)
        for i in range(n):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x0 + (x1 - x0) * i / (n - 1)
            ps.pose.position.y = y0 + (y1 - y0) * i / (n - 1)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.reached.clear()
        self._own_stamp = path.header.stamp
        self.plan_pub.publish(path)

    def stop(self):
        """Empty plan -> DWA has nothing to follow and stops. Sent a few times:
        a single message is sometimes missed while DWA is in a recovery backup."""
        empty = Path()
        empty.header.frame_id = "map"
        for _ in range(3):
            self.plan_pub.publish(empty)
            time.sleep(0.3)


# ---------------------------------------------------------------- mission
class Mission:
    def __init__(self, node, bridge_url, capture_interval):
        self.node = node
        self.bridge = httpx.Client(base_url=bridge_url, timeout=10)
        self.capture_interval = capture_interval
        data = json.load(open(LOCATIONS))
        self.courses = data.pop("courses", {})
        self.locations = data
        self.transit = self._load_transit()
        self.regions = self._load_regions()
        self.clear_map = ClearSpots(MAP_YAML)
        self.lock = threading.RLock()
        self.seen_messages = set()
        self.job = None              # {"thread", "cancel", "command_id", "destination"}
        self.prev_room = None        # room the car last finished (for TRANSIT detours)
        self.frames = OrderedDict()  # capture_id -> record
        self.frame_jpegs = {}        # capture_id -> bytes (VLM input exactly as sent)
        self.log = []
        self.state = {"stage": "idle", "picked": [], "transcript": None, "parsed": None,
                      "room": None, "stop_index": 0, "stops": [], "skipped": [],
                      "error": None, "summary": None, "dog": {}, "where": None, "planning": False,
                      "started_at": None, "finished_at": None}

    # -- setup helpers
    @staticmethod
    def _load_transit():
        sys.path.insert(0, JETRACER)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                import make_factory_locations as mfl
            return dict(mfl.TRANSIT)
        except Exception as exc:
            print(f"warning: no TRANSIT detours ({exc})", file=sys.stderr)
            return {}

    @staticmethod
    def _load_regions():
        sys.path.insert(0, JETRACER)
        try:
            import where_am_i
            return where_am_i, where_am_i.load_regions(MAP_YAML)
        except Exception as exc:
            print(f"warning: no room boundaries ({exc})", file=sys.stderr)
            return None, []

    def where(self, x, y):
        mod, regions = self.regions
        if not mod:
            return None, None
        region, _ = mod.locate(x, y, regions)
        if region is None:
            return None, "Outside every room and hallway"
        return (region["id"] if region["kind"] == "room" else None), region["name"]

    def note(self, text):
        line = f"{time.strftime('%H:%M:%S')}  {text}"
        print(line, flush=True)
        with self.lock:
            self.log.append(line)
            del self.log[:-300]

    def route(self, prev, dest):
        """Stops for one destination: TRANSIT detour from the previous room, then the room sweep."""
        stops = self.courses.get(f"sweep_{dest.lower()}", [dest])
        lead = self.transit.get((prev, dest), []) if prev else []
        return lead + stops

    # -- UI actions
    def start(self, rooms_text):
        """Dropdown mode: build a fixed sentence from the picked rooms; the parse must match them."""
        rooms = [room_key(r) for r in rooms_text]
        bad = [t for t, r in zip(rooms_text, rooms) if r not in ROOMS]
        if not rooms or bad:
            raise HTTPException(400, f"unknown room name(s): {bad}. Use: {', '.join(r.lower() for r in ROOMS)}")
        if len(set(rooms)) != len(rooms):
            raise HTTPException(400, "each room only once")
        names = [r.lower().replace("_", " ") for r in rooms]
        transcript = "inspect " + (names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1])
        return self._send_command(transcript, expect=rooms)

    def start_text(self, text):
        """Free-text mode: the sentence goes to the server's language model unchanged (as an ASR
        transcript would); the rooms are whatever the model reads from it."""
        text = " ".join(str(text or "").split())
        if not text:
            raise HTTPException(400, "type a command first")
        if len(text) > 500:
            raise HTTPException(400, "command too long (max 500 characters)")
        return self._send_command(text, expect=None)

    def _check_ready(self):
        with self.lock:
            if self.job or self.state["stage"] in ("parsing", "inspecting", "returning"):
                raise HTTPException(409, "an inspection is already running")
        if not self.node.sim_running():
            raise HTTPException(503, "Isaac Sim is not playing (no /clock) -- press Play first")
        for _ in range(30):                          # TF can take a moment right after startup
            if self.node.pose() is not None:
                break
            time.sleep(0.1)
        if self.node.pose() is None:
            raise HTTPException(503, "no robot pose (map->base_link) -- is the nav stack running and localized?")
        status = self.bridge.get("/bridge/v1/status").json()
        if status.get("phase") != "idle":
            raise HTTPException(409, f"dog-client is busy (phase {status.get('phase')})")

    def _send_command(self, transcript, expect):
        self._check_ready()
        with self.lock:
            self.frames.clear()
            self.frame_jpegs.clear()
            self.state.update(stage="parsing", picked=list(expect or []), transcript=transcript, parsed=None,
                              room=None, stop_index=0, stops=[], skipped=[], error=None, summary=None,
                              started_at=now_iso(), finished_at=None)
            self.prev_room = None
        self.note(f"command -> dog-client: {transcript!r}")
        t0 = time.time()
        r = self.bridge.post("/bridge/v1/transcripts", json={"transcript": transcript}, timeout=120)
        body = r.json() if r.headers.get("content-type", "").startswith("application/json") else {"raw": r.text}
        action = body.get("action") or {}
        parsed = (action.get("parameters") or {}).get("destinations")
        with self.lock:
            self.state["parsed"] = {"http": r.status_code, "seconds": round(time.time() - t0, 2), **body}
        self.note(f"server parsed in {time.time() - t0:.2f}s -> {parsed or action.get('command_name')} "
                  f"({body.get('status')})")
        published = r.status_code == 200 and body.get("status") == "published" and parsed
        if expect is not None and published and parsed != expect:
            error = f"server reply did not match the picked rooms: parsed={parsed}, picked={expect}"
        elif published and not all(d in ROOMS for d in parsed):
            error = f"the command names places that are not inspectable rooms: {parsed}"
        elif not published and parsed:
            error = (f"The language model read {parsed}, but dog-client did not start the patrol "
                     f"({body.get('status') or f'HTTP {r.status_code}'}; is the control loop running?).")
        elif not published:
            reason = (action.get("parameters") or {}).get("reason") or body.get("status") or f"HTTP {r.status_code}"
            error = (f"The language model did not read a room list from that sentence "
                     f"({action.get('command_name') or 'no action'}: {reason}).")
        else:
            error = None
        if error:
            self.bridge.post("/bridge/v1/stop")
            with self.lock:
                self.state.update(stage="error", error=error)
            raise HTTPException(422 if expect is None else 502, error)
        with self.lock:
            self.state.update(stage="inspecting", picked=parsed)
        return self.snapshot()

    def stop_all(self):
        self.note("STOP pressed")
        try:
            self.bridge.post("/bridge/v1/stop")      # -> navigation_stop for the control loop
        except httpx.HTTPError:
            pass
        self._cancel_job()
        self.node.stop()
        with self.lock:
            if self.state["stage"] in ("parsing", "inspecting", "returning"):
                self.state.update(stage="stopped", finished_at=now_iso())

    # -- control program
    def _cancel_job(self):
        with self.lock:
            job = self.job
        if job:
            job["cancel"].set()
            job["thread"].join(timeout=15)

    def control_loop(self):
        try:
            self.bridge.post("/bridge/v1/stop")      # clear stale tasks, per the integration guide
        except httpx.HTTPError:
            pass
        while True:
            try:
                r = self.bridge.get("/bridge/v1/commands/next")
                if r.status_code == 200:
                    self._handle_message(r.json())
                    continue
            except httpx.HTTPError as exc:
                with self.lock:
                    busy = self.job is not None
                if busy:                             # lost the client: stop moving (integration guide)
                    self.note(f"dog-client unreachable ({exc}) -- stopping the car")
                    self._cancel_job()
                    self.node.stop()
                time.sleep(1.0)
            time.sleep(0.2)

    def _ack(self, message_id):
        try:
            self.bridge.post(f"/bridge/v1/commands/{message_id}/ack")
        except httpx.HTTPError as exc:
            self.note(f"ack failed: {exc}")

    def _report(self, command_id, status, detail=""):
        for attempt in range(5):
            try:
                r = self.bridge.post("/bridge/v1/navigation/reports",
                                     json={"command_id": command_id, "status": status, "detail": detail})
                self.note(f"report {status} for {command_id} -> {r.status_code}")
                return
            except httpx.HTTPError as exc:
                self.note(f"report failed ({exc}), retrying")
                time.sleep(1 + attempt)

    def _handle_message(self, msg):
        mid = msg["message_id"]
        if mid in self.seen_messages:                # GET is a resend until ACKed
            self._ack(mid)
            return
        self.seen_messages.add(mid)
        if msg["type"] == "navigation_target":
            self._cancel_job()
            cancel = threading.Event()
            job = {"cancel": cancel, "command_id": msg["command_id"], "destination": msg["destination"]}
            job["thread"] = threading.Thread(target=self._run_target, args=(job,), daemon=True)
            with self.lock:
                self.job = job
            job["thread"].start()
            self._ack(mid)
            self.note(f"target {msg['destination']} ({msg['command_id']})")
        elif msg["type"] == "navigation_stop":
            with self.lock:
                job = self.job
            self._cancel_job()
            self.node.stop()
            self._ack(mid)                           # only after the car has been told to stop
            if job and job["command_id"]:            # the return to START is ours, not dog-client's
                self._report(job["command_id"], "cancelled", msg.get("reason", "stopped"))
            with self.lock:
                if self.state["stage"] in ("parsing", "inspecting", "returning"):
                    self.state.update(stage="stopped", finished_at=now_iso())
            self.note(f"stop ({msg.get('reason')})")

    def _drive(self, name, cancel):
        self.node.idle = False
        try:
            return self._drive_inner(name, cancel)
        finally:
            self.node.idle = True

    def _drive_inner(self, name, cancel):
        """Drive to one named stop. -> 'reached' | 'cancelled' | 'stuck' | 'timeout' | 'no path' | 'unknown'"""
        loc = self.locations.get(name)
        if loc is None:
            return "unknown"
        gx, gy = loc["x"], loc["y"]
        p = self.node.pose()
        if p and math.hypot(p[0] - gx, p[1] - gy) < REACHED_M:
            return "reached"                        # already there (A* would return an empty path)
        if p and self.clear_map.in_padding(p[0], p[1]):
            if self._escape(p, cancel) == "cancelled":
                return "cancelled"
        attempts = 0
        while True:
            attempts += 1
            answer = self._request_plan(name, gx, gy, cancel)
            if answer == "cancelled":
                return answer
            if answer == "planned":
                return self._follow(gx, gy, cancel)
            # A* found no path: from inside its obstacle padding it never can, so back out
            # and ask once more; otherwise the stop is unreachable -> skip it
            p = self.node.pose()
            if attempts > MAX_ESCAPES or not p:
                return "no path"
            if self._escape(p, cancel) == "cancelled":
                return "cancelled"

    def _request_plan(self, name, gx, gy, cancel):
        """Send one goal and wait for A*'s answer. -> 'planned' | 'failed' | 'cancelled'"""
        t_nav = time.time()
        with self.lock:
            self.state["planning"] = True
        try:
            self.node.navigate(name)
            while time.time() - t_nav < PLAN_WAIT_S:
                if cancel.wait(0.2):
                    self.node.stop()
                    return "cancelled"
                if self.node.plan_t >= t_nav:
                    end = self.node.plan_end
                    if end and math.hypot(end[0] - gx, end[1] - gy) < PLAN_MATCH_M:
                        return "planned"
                    # a late plan for some earlier goal: don't let DWA drive it
                    self.node.stop()
                    self.node.plan_t = 0.0
                if self.node.plan_fail_t >= t_nav:
                    return "failed"
            return "failed"
        finally:
            with self.lock:
                self.state["planning"] = False

    def _follow(self, gx, gy, cancel):
        """DWA is following our plan. -> 'reached' | 'cancelled' | 'stuck' | 'timeout'"""
        t0 = last_progress = time.time()
        best = math.inf
        while True:
            if cancel.wait(0.2):
                self.node.stop()
                return "cancelled"
            p = self.node.pose()
            if p:
                d = math.hypot(p[0] - gx, p[1] - gy)
                if d < REACHED_M:
                    return "reached"
                # /goal_reached alone is not trusted: when the distance check above
                # finished the previous stop first, DWA's own /goal_reached for that stop
                # can arrive after this goal was sent and would end this leg at once
                if self.node.reached.is_set():
                    if d < REACHED_TRUST_M:
                        return "reached"
                    self.node.reached.clear()
                if d < best - PROGRESS_M:
                    best, last_progress = d, time.time()
            if time.time() - last_progress > STUCK_S:
                self.node.stop()
                return "stuck"
            if time.time() - t0 > LEG_TIMEOUT_S:
                self.node.stop()
                return "timeout"

    def _escape(self, p, cancel):
        target = self.clear_map.nearest(p[0], p[1])
        if target is None:
            return "none"
        self.note(f"  ({p[0]:.2f}, {p[1]:.2f}): no plan possible this close to an obstacle -- backing out to "
                  f"({target[0]:.2f}, {target[1]:.2f})")
        self.node.follow([(p[0], p[1]), target])
        t0 = time.time()
        while time.time() - t0 < ESCAPE_S:
            if cancel.wait(0.2):
                self.node.stop()
                return "cancelled"
            q = self.node.pose()
            if q and math.hypot(q[0] - target[0], q[1] - target[1]) < 0.35:
                break
        return "done"

    def _run_target(self, job):
        dest, cancel = job["destination"], job["cancel"]
        stops = self.route(self.prev_room, dest)
        with self.lock:
            self.state.update(room=dest, stops=stops, stop_index=0)
        self.note(f"{dest}: {len(stops)} stops {stops}")
        skipped = []
        for i, name in enumerate(stops):
            with self.lock:
                self.state["stop_index"] = i
            result = self._drive(name, cancel)
            self.note(f"  {i + 1}/{len(stops)} {name}: {result}")
            if result == "cancelled":
                with self.lock:
                    if self.job is job:
                        self.job = None
                return
            if result != "reached":
                skipped.append(f"{name} ({result})")
                with self.lock:
                    self.state["skipped"].append(f"{dest}: {name} ({result})")
        with self.lock:
            self.state["stop_index"] = len(stops)
        try:
            remaining = self.bridge.get("/bridge/v1/status").json().get("remaining_destinations", [])
        except httpx.HTTPError:
            remaining = None
        self.prev_room = dest
        with self.lock:
            if self.job is job:
                self.job = None
        self._report(job["command_id"], "arrived",
                     f"swept {len(stops) - len(skipped)}/{len(stops)} points" + (f"; skipped {skipped}" if skipped else ""))
        if remaining == []:
            self._return_home()

    def _return_home(self):
        cancel = threading.Event()
        job = {"cancel": cancel, "command_id": None, "destination": "START"}
        job["thread"] = threading.current_thread()
        with self.lock:
            self.job = job
            stops = self.transit.get((self.prev_room, "START"), []) + ["START"]
            self.state.update(stage="returning", room="START", stops=stops, stop_index=0)
        self.note("all rooms done -> back to START")
        for i, name in enumerate(stops):
            with self.lock:
                self.state["stop_index"] = i
            result = self._drive(name, cancel)
            self.note(f"  {name}: {result}")
            if result == "cancelled":
                break
        with self.lock:
            if self.job is job:
                self.job = None
            if self.state["stage"] == "returning":
                self.state.update(stage="done", stop_index=len(stops), finished_at=now_iso())

    # -- camera program
    def camera_loop(self):
        while True:
            time.sleep(self.capture_interval)
            with self.lock:
                job = self.job
            if not job or not job["command_id"]:
                continue
            try:
                st = self.bridge.get("/bridge/v1/status").json()
            except httpx.HTTPError:
                continue
            cmd = st.get("active_command_id")
            if st.get("phase") != "navigating" or cmd != job["command_id"]:
                continue
            p = self.node.pose()
            in_room = p and self.where(p[0], p[1])[0] == job["destination"]
            if not in_room:                          # only frames of the room being inspected
                continue
            room_name = self.where(p[0], p[1])[1]        # e.g. "Hall B - Warehouse"
            jpeg = self.node.frame_jpeg(label=f"Location: {room_name}")
            if jpeg is None:
                continue
            cap = str(uuid.uuid4())
            location = f"{room_name}, map position ({p[0]:.1f}, {p[1]:.1f}) m"   # server's location slot
            rec = {"capture_id": cap, "command_id": cmd, "room": job["destination"], "location": location,
                   "pose": [round(p[0], 2), round(p[1], 2)], "sent_at": now_iso(), "t_sent": time.time(),
                   "status": "UPLOADING", "seconds": None, "result": None}
            try:
                r = self.bridge.post("/bridge/v1/images", data={"command_id": cmd, "capture_id": cap,
                                                                "captured_at": rec["sent_at"],
                                                                "location": location},
                                     files={"file": ("frame.jpg", jpeg, "image/jpeg")})
            except httpx.HTTPError as exc:
                self.note(f"image upload failed: {exc}")
                continue
            if r.status_code == 429:                 # 2 frames still being analysed: skip this one
                continue
            if r.status_code != 202:
                self.note(f"image rejected {r.status_code}: {r.text[:120]}")
                continue
            rec["status"] = "PENDING"
            with self.lock:
                self.frames[cap] = rec
                self.frame_jpegs[cap] = jpeg
                while len(self.frames) > MAX_FRAMES_KEPT:
                    old, _ = self.frames.popitem(last=False)
                    self.frame_jpegs.pop(old, None)

    def results_loop(self):
        while True:
            time.sleep(0.4)
            with self.lock:
                pending = [c for c, f in self.frames.items() if f["status"] == "PENDING"]
            for cap in pending:
                try:
                    res = self.bridge.get(f"/bridge/v1/images/{cap}").json()
                except (httpx.HTTPError, ValueError):
                    continue
                if res.get("status") in ("COMPLETED", "FAILED", "CANCELLED"):
                    with self.lock:
                        f = self.frames.get(cap)
                        if f:
                            f.update(status=res["status"], seconds=round(time.time() - f["t_sent"], 2),
                                     result=res.get("result") or res)
            try:
                st = self.bridge.get("/bridge/v1/status").json()
            except (httpx.HTTPError, ValueError):
                st = {"error": "dog-client unreachable"}
            p = self.node.pose()
            if p and (abs(p[0]) > 1000 or abs(p[1]) > 1000):
                p = None                             # physics blew up: position is garbage
            with self.lock:
                running = self.state["stage"] in ("inspecting", "returning")
            if running and not self.node.sim_running():
                self.note("simulator stopped (no /clock for 5 s) -- inspection stopped. "
                          "In Isaac: Stop, then Play, then start again.")
                self.stop_all()
                with self.lock:
                    self.state.update(stage="error", error="Simulator stopped during the run "
                                      "(Isaac Sim: press Stop, then Play, then start the inspection again).")
            with self.lock:
                self.state["dog"] = st
                if st.get("last_summary") and self.state["stage"] in ("inspecting", "returning", "done"):
                    self.state["summary"] = st["last_summary"]
                self.state["where"] = ({"x": round(p[0], 2), "y": round(p[1], 2), "name": self.where(p[0], p[1])[1]}
                                       if p else None)

    def snapshot(self):
        with self.lock:
            frames = [{k: v for k, v in f.items() if k != "t_sent"} for f in self.frames.values()]
            return {**self.state, "frames": frames, "log": self.log[-60:],
                    "rooms": [r.lower().replace("_", " ") for r in ROOMS]}


# ---------------------------------------------------------------- web
def make_app(mission, recorder):
    app = FastAPI(title="Factory inspection")

    @app.get("/api/record")
    def record_status():
        return recorder.status()

    @app.post("/api/record/start")
    def record_start(body: dict | None = None):
        return recorder.start(auto=bool((body or {}).get("auto")))

    @app.post("/api/record/stop")
    def record_stop():
        return recorder.stop()

    @app.get("/")
    def index():
        return FileResponse(os.path.join(STATIC, "index.html"))

    @app.get("/api/state")
    def state():
        return JSONResponse(mission.snapshot())

    @app.post("/api/start")
    def start(body: dict):
        if "text" in body:                           # free-text command (language model reads the rooms)
            return mission.start_text(body["text"])
        return mission.start(body.get("rooms", []))

    @app.post("/api/stop")
    def stop():
        mission.stop_all()
        return {"ok": True}

    @app.get("/api/map.json")
    def map_info():
        """Simple floor plan for the UI's map: room/hallway rectangles and stop positions (map frame, m)."""
        _, regions = mission.regions
        return {"regions": [{k: r[k] for k in ("kind", "id", "name", "rect")} for r in regions],
                "points": {k: [v["x"], v["y"]] for k, v in mission.locations.items()
                           if isinstance(v, dict) and "x" in v}}

    @app.get("/api/pose")
    def pose():
        p = mission.node.pose()
        if not p or abs(p[0]) > 1000 or abs(p[1]) > 1000:
            return {"pose": None}
        return {"pose": [round(p[0], 2), round(p[1], 2), round(p[2], 3)]}

    @app.get("/api/frame/{capture_id}.jpg")
    def frame(capture_id: str):
        jpeg = mission.frame_jpegs.get(capture_id)
        if jpeg is None:
            raise HTTPException(404)
        return Response(jpeg, media_type="image/jpeg")

    @app.get("/api/live.jpg")
    def live():
        jpeg = mission.node.frame_jpeg(max_width=640, quality=70)
        if jpeg is None:
            raise HTTPException(503, "no camera frame")
        return Response(jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/chase.jpg")
    def chase():
        jpeg = mission.node.frame_jpeg(quality=70, source="chase")
        if jpeg is None:
            raise HTTPException(503, "no chase camera frame (/chase_rgb)")
        return Response(jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/birdseye.jpg")
    def birdseye():
        jpeg = mission.node.frame_jpeg(quality=70, source="birdseye")
        if jpeg is None:
            raise HTTPException(503, "no bird's-eye camera frame (/birdseye_rgb)")
        return Response(jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    return app


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to open the page from another computer")
    ap.add_argument("--bridge", default="http://127.0.0.1:8090", help="dog-client bridge URL")
    ap.add_argument("--capture-interval", type=float, default=4.0, help="seconds between frames sent to the VLM")
    args = ap.parse_args()

    rclpy.init()
    node = CarNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    mission = Mission(node, args.bridge, args.capture_interval)
    for loop in (mission.control_loop, mission.camera_loop, mission.results_loop):
        threading.Thread(target=loop, daemon=True).start()
    recorder = Recorder()
    AutoStop(recorder, lambda: mission.state["stage"]).start()
    print(f"inspection UI on http://{args.host}:{args.port}  (dog-client {args.bridge})", flush=True)
    try:
        uvicorn.run(make_app(mission, recorder), host=args.host, port=args.port, log_level="warning")
    finally:
        recorder.stop()                              # finish the video, restore notifications
        node.stop()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

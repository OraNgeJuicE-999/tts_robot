#!/usr/bin/env python3
"""Robot server: lets a remote program drive the simulated robot over HTTP.

Runs on the simulator machine, next to Isaac Sim. The remote side uses the
`robot_client` package (no ROS, no UI) to send commands, follow their
progress, pull camera images and reset the whole setup.

    remote robot_client --HTTP--> this server --ROS 2--> vlm_bridge / goal_bridge -> A* -> DWA -> Isaac Sim

Commands go into the stack you already have:
    {"text": "go to the loading bay"}   -> /transcript    -> vlm_bridge -> /robot_command
    {"command": {...}}                  -> /robot_command  (same JSON goal_bridge reads)
goal_bridge turns each command into one /goal_pose (navigate) or a sequence
of them (courses); the server follows /goal_pose + /goal_reached to report
when the task is done.

This server also owns the navigation launch (full_launch.py by default, which
includes RViz): it starts it, and a reset stops it, resets Isaac Sim and starts
it again, so every run begins from a clean slate.

HTTP API (JSON unless noted; send `Authorization: Bearer <token>` if a token is set):
    GET  /v1/health                    server, launch and simulator-control status
    POST /v1/commands                  {"text": "..."} or {"command": {...}} -> task
    GET  /v1/tasks/{task_id}           one task's progress
    GET  /v1/status                    current task + robot pose
    POST /v1/stop                      stop the robot, cancel the task
    GET  /v1/camera                    image/jpeg (?max_width=640&max_age=1.0); headers carry pose/age
    POST /v1/reset                     {"reload_scene": false, "restart_launch": true} -> step report

Run (sourced workspace, Isaac Sim open with the isaacsim.ros2.sim_control extension enabled):
    ros2 run jetracer_navigation robot_server -- \\
        --launch-arg map_yaml_file:=$HOME/tts_robot/maps/factory_with_objects01.yaml \\
        --scene $HOME/tts_robot/jetracer/factory.usda --token SECRET
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
import uuid
from dataclasses import dataclass, field

import cv2
import rclpy
import uvicorn
from cv_bridge import CvBridge
from fastapi import Depends, FastAPI, Header, HTTPException, Response
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from pydantic import BaseModel
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from simulation_interfaces.msg import Result, SimulationState
from simulation_interfaces.srv import LoadWorld, ResetSimulation, SetSimulationState
from std_msgs.msg import Bool, String

# nodes that must be up before the launch counts as ready after a (re)start
DEFAULT_READY_NODES = ["map_server", "amcl", "a_star_planner", "dwa_controller", "goal_bridge"]


# ---------------------------------------------------------------- tasks

@dataclass
class Task:
    task_id: str
    kind: str                       # "text" | "command"
    request: dict
    state: str = "running"          # running | arrived | no_goal | failed | cancelled
    detail: str = ""
    created: float = field(default_factory=time.time)
    finished: float | None = None
    interpreted_command: dict | None = None   # what reached /robot_command (VLM output for text)
    goals: list = field(default_factory=list)  # [{"x", "y", "yaw", "t"}] published by goal_bridge
    goals_reached: int = 0
    last_reached: float | None = None          # monotonic
    started_mono: float = field(default_factory=time.monotonic)

    def finish(self, state, detail=""):
        if self.state == "running":
            self.state, self.detail, self.finished = state, detail, time.time()

    def as_dict(self):
        return {
            "task_id": self.task_id, "kind": self.kind, "request": self.request,
            "state": self.state, "detail": self.detail,
            "created": self.created, "finished": self.finished,
            "interpreted_command": self.interpreted_command,
            "goals": self.goals, "goals_reached": self.goals_reached,
        }


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# ---------------------------------------------------------------- launch supervisor

class LaunchSupervisor:
    """Runs `ros2 launch <package> <file> <args>` as a child process group so a
    reset can stop everything it started (including RViz) and start it again."""

    def __init__(self, package, launch_file, launch_args, log_path):
        self.cmd = ["ros2", "launch", package, launch_file, *launch_args]
        self.log_path = log_path
        self.proc = None
        self.lock = threading.Lock()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        with self.lock:
            if self.running():
                return
            log = open(self.log_path, "ab")
            log.write(f"\n===== {time.ctime()} start: {' '.join(self.cmd)}\n".encode())
            log.flush()
            # own session/process group: one signal reaches every node it spawns
            self.proc = subprocess.Popen(self.cmd, stdout=log, stderr=subprocess.STDOUT,
                                         start_new_session=True)

    def stop(self, timeout=15.0):
        with self.lock:
            if not self.running():
                self.proc = None
                return
            pgid = os.getpgid(self.proc.pid)
            for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
                try:
                    os.killpg(pgid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.proc.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
            self.proc = None


# ---------------------------------------------------------------- ROS side

class RobotServerNode(Node):
    """Publishes commands into the nav stack, follows its progress, caches the
    camera, and drives Isaac Sim's simulation_interfaces services.

    Deliberately on wall-clock time (not use_sim_time): it must keep working
    while the simulation is stopped -- which is exactly when a reset happens."""

    def __init__(self, opts):
        super().__init__("robot_server")
        self.opts = opts
        self.lock = threading.Lock()
        self.cv_bridge = CvBridge()
        self.tasks: dict[str, Task] = {}
        self.current: Task | None = None
        self.latest_image = None    # (Image msg, pose dict, monotonic arrival)
        self.latest_pose = None     # {"x", "y", "yaw", "q", "t"}

        sensors = MutuallyExclusiveCallbackGroup()
        self.service_group = ReentrantCallbackGroup()

        self.transcript_pub = self.create_publisher(String, "/transcript", 10)
        self.command_pub = self.create_publisher(String, "/robot_command", 10)
        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        self.create_subscription(String, "/robot_command", self.on_robot_command, 10, callback_group=sensors)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal_pose, 10, callback_group=sensors)
        self.create_subscription(Bool, "/goal_reached", self.on_goal_reached, 10, callback_group=sensors)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10, callback_group=sensors)
        self.create_subscription(Image, opts.image_topic, self.on_image, 10, callback_group=sensors)

        self.reset_client = self.create_client(ResetSimulation, "/reset_simulation", callback_group=self.service_group)
        self.state_client = self.create_client(SetSimulationState, "/set_simulation_state",
                                               callback_group=self.service_group)
        self.load_client = self.create_client(LoadWorld, "/load_world", callback_group=self.service_group)

        self.create_timer(0.2, self.update_task, callback_group=sensors)

    # ---- commands / tasks ----------------------------------------------------

    def submit(self, kind, request):
        with self.lock:
            if self.current is not None and self.current.state == "running":
                self.current.finish("cancelled", "superseded by a new command")
            task = Task(task_id=uuid.uuid4().hex[:12], kind=kind, request=request)
            self.tasks[task.task_id] = task
            self.current = task
        if kind == "text":
            self.transcript_pub.publish(String(data=request["text"]))
        else:
            self.command_pub.publish(String(data=json.dumps(request["command"])))
        self.get_logger().info(f"task {task.task_id}: {kind} {request}")
        return task

    def stop_robot(self):
        # empty path -> dwa_controller drops its plan and publishes zero speed
        path = Path()
        path.header.frame_id = "map"   # stamp left 0 = "latest", valid on sim or wall clock
        self.plan_pub.publish(path)

    def cancel(self, detail):
        self.stop_robot()
        with self.lock:
            if self.current is not None:
                self.current.finish("cancelled", detail)

    def on_robot_command(self, msg):
        with self.lock:
            task = self.current
            if task is None or task.state != "running" or task.interpreted_command is not None:
                return
        try:
            task.interpreted_command = json.loads(msg.data)
        except json.JSONDecodeError:
            task.interpreted_command = {"raw": msg.data}

    def on_goal_pose(self, msg):
        p = msg.pose.position
        with self.lock:
            task = self.current
            if task is not None and task.state == "running":
                task.goals.append({"x": round(p.x, 3), "y": round(p.y, 3),
                                   "yaw": round(yaw_of(msg.pose.orientation), 3), "t": time.time()})
                task.last_reached = None   # a new leg started

    def on_goal_reached(self, msg):
        if not msg.data:
            return
        with self.lock:
            task = self.current
            if task is not None and task.state == "running":
                task.goals_reached += 1
                task.last_reached = time.monotonic()

    def update_task(self):
        """running -> arrived / no_goal / failed, from what the stack did."""
        o = self.opts
        timed_out = None
        with self.lock:
            task = self.current
            if task is None or task.state != "running":
                return
            age = time.monotonic() - task.started_mono
            no_goal_after = o.text_goal_timeout if task.kind == "text" else o.goal_timeout
            if not task.goals and age > no_goal_after:
                task.finish("no_goal", "no navigation goal was produced for this command "
                            "(unknown destination, or not a navigation command)")
            elif task.last_reached is not None and time.monotonic() - task.last_reached > o.arrive_settle:
                # reached, and goal_bridge did not send a next leg -> the whole task is done
                task.finish("arrived")
            elif age > o.task_timeout:
                timed_out = task
                task.finish("failed", f"timeout after {o.task_timeout:.0f} s")
        if timed_out is not None:
            self.stop_robot()

    # ---- sensors -------------------------------------------------------------

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        with self.lock:
            self.latest_pose = {"x": p.x, "y": p.y, "yaw": yaw_of(q),
                                "q": (q.x, q.y, q.z, q.w), "t": time.monotonic()}

    def on_image(self, msg):
        with self.lock:
            self.latest_image = (msg, self.latest_pose, time.monotonic())

    def fresh_frame(self, max_age, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.lock:
                frame = self.latest_image
            if frame is not None and time.monotonic() - frame[2] <= max_age:
                return frame
            time.sleep(0.05)
        return None

    def encode_jpeg(self, msg, max_width=0, quality=85):
        img = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = img.shape[:2]
        if max_width and w > max_width:
            img = cv2.resize(img, (max_width, round(h * max_width / w)), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            raise RuntimeError("JPEG encode failed")
        return buf.tobytes()

    # ---- simulator control ---------------------------------------------------

    def sim_control_available(self):
        return self.reset_client.service_is_ready() and self.state_client.service_is_ready()

    def call_service(self, client, request, timeout_s):
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f"{client.srv_name} not available -- is Isaac Sim running with the "
                               "isaacsim.ros2.sim_control extension enabled?")
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if time.monotonic() > deadline:
                raise TimeoutError(f"{client.srv_name} did not answer within {timeout_s:.0f} s")
            time.sleep(0.05)
        return future.result()

    def reset_simulation(self, reload_scene):
        if reload_scene:
            if not self.opts.scene:
                raise RuntimeError("reload_scene needs the server started with --scene <file.usd>")
            req = LoadWorld.Request()
            req.uri = self.opts.scene
            req.ignore_missing_or_unsupported_assets = True
            reply = self.call_service(self.load_client, req, timeout_s=180.0)
            what = "load_world"
        else:
            reply = self.call_service(self.reset_client,
                                      ResetSimulation.Request(scope=ResetSimulation.Request.SCOPE_ALL),
                                      timeout_s=60.0)
            what = "reset_simulation"
        if reply.result.result != Result.RESULT_OK:
            raise RuntimeError(f"{what}: {reply.result.error_message or reply.result.result}")

    def play_simulation(self):
        req = SetSimulationState.Request()
        req.state.state = SimulationState.STATE_PLAYING
        reply = self.call_service(self.state_client, req, timeout_s=30.0)
        if reply.result.result not in (Result.RESULT_OK, SetSimulationState.Response.ALREADY_IN_TARGET_STATE):
            raise RuntimeError(f"set_simulation_state: {reply.result.error_message or reply.result.result}")

    def wait_for_spawn_odom(self, after, timeout_s):
        """A fresh /odom (received after `after`) back near its origin = the car is at spawn."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self.lock:
                pose = self.latest_pose
            if pose is not None and pose["t"] > after and math.hypot(pose["x"], pose["y"]) < 0.3:
                time.sleep(0.5)   # let the car settle on its suspension
                with self.lock:
                    return self.latest_pose
            time.sleep(0.1)
        raise TimeoutError(f"/odom did not come back at the spawn point within {timeout_s:.0f} s")

    def wait_for_nodes(self, names, timeout_s):
        deadline = time.monotonic() + timeout_s
        missing = names
        while time.monotonic() < deadline:
            present = set(self.get_node_names())
            missing = [n for n in names if n not in present]
            if not missing:
                return
            time.sleep(0.5)
        raise TimeoutError(f"launch not ready after {timeout_s:.0f} s, missing nodes: {missing}")

    def wait_for_nodes_gone(self, names, timeout_s):
        """After stopping the launch, wait until its nodes leave the ROS graph --
        otherwise their lingering names would make the restart look 'ready'
        before the new nodes exist."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            left = [n for n in names if n in set(self.get_node_names())]
            if not left:
                return
            time.sleep(0.3)
        raise TimeoutError(f"old nodes still visible after {timeout_s:.0f} s: {left}")

    def publish_initial_pose(self, pose, wait_s=10.0):
        """Like set_initial_pose.py: the map was built from the spawn point, so
        odom pose == map pose right after a reset."""
        deadline = time.monotonic() + wait_s
        while self.initialpose_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.2)     # wait for amcl to subscribe, or the message is lost
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"   # stamp left 0 = "latest"
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose["x"], pose["y"]
        o = msg.pose.pose.orientation
        o.x, o.y, o.z, o.w = pose["q"]
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05 ** 2
        cov[35] = math.radians(3) ** 2
        msg.pose.covariance = cov
        for _ in range(3):      # amcl may still be activating; repeat a few times
            self.initialpose_pub.publish(msg)
            time.sleep(0.5)
        return self.initialpose_pub.get_subscription_count()


# ---------------------------------------------------------------- HTTP side

class CommandIn(BaseModel):
    text: str | None = None          # natural language -> vlm_bridge
    command: dict | None = None      # robot_command JSON -> goal_bridge


class ResetIn(BaseModel):
    reload_scene: bool = False       # reopen the scene file instead of a physics reset
    restart_launch: bool = True      # stop + start the navigation launch (incl. RViz)


def build_app(node: RobotServerNode, launch: LaunchSupervisor | None, opts):
    app = FastAPI(title="Robot server", version="1")
    reset_lock = threading.Lock()

    def auth(authorization: str | None = Header(default=None)):
        if opts.token and authorization != f"Bearer {opts.token}":
            raise HTTPException(401, "missing or wrong token")

    def not_resetting():
        if reset_lock.locked():
            raise HTTPException(409, "a reset is in progress")

    deps = [Depends(auth)]

    @app.get("/v1/health", dependencies=deps)
    def health():
        return {"ok": True,
                "launch": None if launch is None else {"managed": True, "running": launch.running(),
                                                        "command": " ".join(launch.cmd)},
                "sim_control": node.sim_control_available(),
                "camera": node.latest_image is not None,
                "odom": node.latest_pose is not None,
                "resetting": reset_lock.locked()}

    @app.post("/v1/commands", dependencies=deps + [Depends(not_resetting)])
    def post_command(body: CommandIn):
        if (body.text is None) == (body.command is None):
            raise HTTPException(422, 'send exactly one of {"text": ...} or {"command": {...}}')
        if body.text is not None:
            if not body.text.strip():
                raise HTTPException(422, "text must not be blank")
            task = node.submit("text", {"text": body.text.strip()})
        else:
            if not isinstance(body.command.get("command_name"), str):
                raise HTTPException(422, "command needs a string command_name (as goal_bridge expects)")
            task = node.submit("command", {"command": body.command})
        return task.as_dict()

    @app.get("/v1/tasks/{task_id}", dependencies=deps)
    def get_task(task_id: str):
        with node.lock:
            task = node.tasks.get(task_id)
            if task is None:
                raise HTTPException(404, "unknown task_id")
            return task.as_dict()

    @app.get("/v1/status", dependencies=deps)
    def status():
        with node.lock:
            pose = node.latest_pose
            return {"task": node.current.as_dict() if node.current else None,
                    "pose": None if pose is None else {k: pose[k] for k in ("x", "y", "yaw")},
                    "pose_age_s": None if pose is None else round(time.monotonic() - pose["t"], 2),
                    "resetting": reset_lock.locked()}

    @app.post("/v1/stop", dependencies=deps)
    def stop():
        node.cancel("stopped by client")
        return {"stopped": True}

    @app.get("/v1/camera", dependencies=deps + [Depends(not_resetting)])
    def camera(max_width: int = 640, max_age: float = 1.0, quality: int = 85):
        frame = node.fresh_frame(max_age)
        if frame is None:
            raise HTTPException(503, "no fresh camera frame (is the simulation playing?)")
        msg, pose, arrived = frame
        jpeg = node.encode_jpeg(msg, max_width, quality)
        headers = {"X-Frame-Age": f"{time.monotonic() - arrived:.3f}",
                   "X-Frame-Stamp": f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}"}
        if pose is not None:
            headers["X-Robot-Pose"] = json.dumps({k: round(pose[k], 3) for k in ("x", "y", "yaw")})
        return Response(content=jpeg, media_type="image/jpeg", headers=headers)

    @app.post("/v1/reset", dependencies=deps)
    def reset(body: ResetIn = ResetIn()):
        if not reset_lock.acquire(blocking=False):
            raise HTTPException(409, "a reset is already in progress")
        steps = []

        def step(name, fn):
            t0 = time.monotonic()
            try:
                detail = fn()
                steps.append({"step": name, "ok": True, "detail": detail or "",
                              "seconds": round(time.monotonic() - t0, 1)})
                return True
            except Exception as exc:  # noqa: BLE001 -- report it, the client decides
                steps.append({"step": name, "ok": False, "detail": str(exc),
                              "seconds": round(time.monotonic() - t0, 1)})
                return False

        try:
            node.cancel("reset")
            restart = body.restart_launch and launch is not None
            if restart:
                step("stop_launch", launch.stop)
                step("old_nodes_gone", lambda: node.wait_for_nodes_gone(opts.ready_nodes, 15.0))
            mark = time.monotonic()
            ok = step("reset_simulation", lambda: node.reset_simulation(body.reload_scene))
            ok = ok and step("play_simulation", node.play_simulation)
            pose_box = {}
            if ok:
                ok = step("robot_at_spawn",
                          lambda: pose_box.update(p=node.wait_for_spawn_odom(mark, opts.spawn_timeout)))
            if restart:
                step("start_launch", launch.start)
                step("launch_ready", lambda: node.wait_for_nodes(opts.ready_nodes, opts.launch_timeout))
            if pose_box.get("p") is not None:
                step("initial_pose", lambda: f"{node.publish_initial_pose(pose_box['p'])} subscriber(s)")
            with node.lock:
                node.latest_image = None   # never hand out a frame from before the reset
        finally:
            reset_lock.release()
        return {"ok": all(s["ok"] for s in steps), "steps": steps}

    return app


def parse_args(argv):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="0.0.0.0", help="0.0.0.0 = reachable from other machines")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--token", default=os.environ.get("ROBOT_SERVER_TOKEN", ""),
                   help="shared secret clients must send (default: $ROBOT_SERVER_TOKEN; empty = no auth)")
    p.add_argument("--launch", default="jetracer_navigation full_launch.py",
                   help='"<package> <launch file>" this server starts and restarts on reset')
    p.add_argument("--launch-arg", action="append", default=[], metavar="NAME:=VALUE",
                   help="argument for the launch, e.g. map_yaml_file:=/path/factory.yaml (repeatable)")
    p.add_argument("--no-launch", action="store_true",
                   help="don't manage a launch (you run the nav stack yourself; reset only resets the sim)")
    p.add_argument("--ready-node", dest="ready_nodes", action="append", default=None,
                   help=f"node that must be up after a (re)start (repeatable; default {DEFAULT_READY_NODES})")
    p.add_argument("--scene", default="", help="scene file for reset with reload_scene=true")
    p.add_argument("--image-topic", default="/rgb")
    p.add_argument("--goal-timeout", type=float, default=5.0,
                   help="s without a /goal_pose before a structured command counts as no_goal")
    p.add_argument("--text-goal-timeout", type=float, default=30.0,
                   help="same for text commands (includes the VLM round trip)")
    p.add_argument("--arrive-settle", type=float, default=2.5,
                   help="s after /goal_reached with no next leg before a task counts as arrived")
    p.add_argument("--task-timeout", type=float, default=600.0)
    p.add_argument("--spawn-timeout", type=float, default=20.0)
    p.add_argument("--launch-timeout", type=float, default=60.0)
    p.add_argument("--launch-log", default=os.path.expanduser("~/.ros/robot_server_launch.log"))
    opts = p.parse_args(argv)
    opts.ready_nodes = opts.ready_nodes or DEFAULT_READY_NODES
    return opts


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--ros-args" in argv:                      # tolerate `ros2 run ... --ros-args ...`
        argv = argv[:argv.index("--ros-args")]
    opts = parse_args([a for a in argv if a != "--"])

    rclpy.init()
    node = RobotServerNode(opts)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    launch = None
    if not opts.no_launch:
        package, launch_file = opts.launch.split()
        os.makedirs(os.path.dirname(opts.launch_log), exist_ok=True)
        launch = LaunchSupervisor(package, launch_file, opts.launch_arg, opts.launch_log)
        launch.start()
        node.get_logger().info(f"started: {' '.join(launch.cmd)} (log: {opts.launch_log})")

    app = build_app(node, launch, opts)
    node.get_logger().info(f"HTTP API on http://{opts.host}:{opts.port}  (token {'on' if opts.token else 'OFF'})")
    try:
        uvicorn.run(app, host=opts.host, port=opts.port, log_level="warning")
    finally:
        if launch is not None:
            launch.stop()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

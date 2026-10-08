"""HTTP client for the robot server (jetracer_navigation/robot_server.py).

No ROS and no UI -- plain Python, so it can live inside whatever program
produces the commands (speech -> text model -> command) and feed camera
frames into whatever consumes them (a VLM).

    from robot_client import RobotClient

    with RobotClient("http://140.96.28.176:8000", token="SECRET") as robot:
        robot.reset()                                   # clean start: Isaac Sim + nav stack
        task = robot.say("go to the loading bay")       # -> vlm_bridge -> goal_bridge
        task = robot.wait(task)                         # until arrived / no_goal / failed
        frame = robot.capture()                         # JPEG bytes + where it was taken
        open("view.jpg", "wb").write(frame.jpeg)
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from typing import Any, Optional

import httpx

FINAL_STATES = {"arrived", "no_goal", "failed", "cancelled"}


class RobotClientError(RuntimeError):
    def __init__(self, message: str, status_code: Optional[int] = None):
        super().__init__(message)
        self.status_code = status_code


@dataclass
class Frame:
    jpeg: bytes
    pose: Optional[dict]        # {"x", "y", "yaw"} of the robot when the frame arrived, or None
    age_s: float                # how old the frame was when it was sent
    stamp: str                  # simulator time stamp "sec.nanosec"


class RobotClient:
    def __init__(self, base_url: str, token: str = "", timeout: float = 15.0,
                 transport: Optional[httpx.BaseTransport] = None):
        headers = {"Authorization": f"Bearer {token}"} if token else {}
        self._http = httpx.Client(base_url=base_url.rstrip("/"), headers=headers, timeout=timeout,
                                  transport=transport)

    # ---- context manager -----------------------------------------------------
    def __enter__(self) -> "RobotClient":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def close(self) -> None:
        self._http.close()

    # ---- commands ------------------------------------------------------------
    def say(self, text: str) -> dict:
        """Natural-language instruction -> the server's vlm_bridge -> goal_bridge."""
        return self._json("POST", "/v1/commands", json={"text": text})

    def command(self, command: dict) -> dict:
        """A robot_command as goal_bridge reads it, e.g.
        {"command_name": "navigate", "parameters": {"destination": "TOP_LEFT"}}."""
        return self._json("POST", "/v1/commands", json={"command": command})

    def navigate(self, destination: str) -> dict:
        """Go to a named location (from the server's locations.json)."""
        return self.command({"command_name": "navigate", "parameters": {"destination": destination}})

    def run_course(self, name: str) -> dict:
        """Drive a named course: "quick_survey" (every room once), "full_survey"
        (every room swept), or one room's sweep, e.g. "sweep_production"."""
        return self.command({"command_name": name})

    def sweep(self, rooms, keep_order: bool = False) -> dict:
        """Sweep (drive all around) one or more rooms, e.g. sweep("production"),
        sweep(["production", "storage"]) or sweep("all"). Rooms are visited in an
        efficient order unless keep_order=True."""
        if isinstance(rooms, str):
            rooms = [rooms]
        return self.command({"command_name": "sweep",
                             "parameters": {"rooms": list(rooms), "keep_order": keep_order}})

    def stop(self) -> dict:
        return self._json("POST", "/v1/stop")

    # ---- progress ------------------------------------------------------------
    def task(self, task_id: str) -> dict:
        return self._json("GET", f"/v1/tasks/{task_id}")

    def status(self) -> dict:
        return self._json("GET", "/v1/status")

    def health(self) -> dict:
        return self._json("GET", "/v1/health")

    def wait(self, task: Any, timeout: float = 600.0, poll: float = 0.5) -> dict:
        """Poll a task (dict from say/command, or its task_id) until it is
        arrived / no_goal / failed / cancelled. Returns the final task."""
        task_id = task["task_id"] if isinstance(task, dict) else str(task)
        deadline = time.monotonic() + timeout
        while True:
            current = self.task(task_id)
            if current["state"] in FINAL_STATES:
                return current
            if time.monotonic() > deadline:
                raise RobotClientError(f"task {task_id} still {current['state']!r} after {timeout:.0f} s")
            time.sleep(poll)

    # ---- camera --------------------------------------------------------------
    def capture(self, max_width: int = 640, max_age: float = 1.0, quality: int = 85) -> Frame:
        """Latest camera frame as JPEG. Refused (RobotClientError 503) if the
        newest frame is older than max_age -- e.g. the simulation is paused."""
        r = self._request("GET", "/v1/camera",
                          params={"max_width": max_width, "max_age": max_age, "quality": quality})
        pose = r.headers.get("X-Robot-Pose")
        return Frame(jpeg=r.content, pose=json.loads(pose) if pose else None,
                     age_s=float(r.headers.get("X-Frame-Age", "nan")),
                     stamp=r.headers.get("X-Frame-Stamp", ""))

    # ---- reset ---------------------------------------------------------------
    def reset(self, reload_scene: bool = False, restart_launch: bool = True,
              timeout: float = 300.0) -> dict:
        """Reset Isaac Sim (physics reset, or reopen the scene file with
        reload_scene=True) and restart the server's navigation launch (incl.
        RViz). Blocks until done; returns {"ok": bool, "steps": [...]}."""
        return self._json("POST", "/v1/reset", timeout=timeout,
                          json={"reload_scene": reload_scene, "restart_launch": restart_launch})

    # ---- plumbing ------------------------------------------------------------
    def _request(self, method: str, path: str, **kwargs) -> httpx.Response:
        try:
            r = self._http.request(method, path, **kwargs)
        except httpx.HTTPError as exc:
            raise RobotClientError(f"{method} {path} failed: {exc}") from exc
        if r.status_code >= 400:
            try:
                detail = r.json().get("detail", r.text)
            except ValueError:
                detail = r.text
            raise RobotClientError(f"{method} {path} -> {r.status_code}: {detail}", r.status_code)
        return r

    def _json(self, method: str, path: str, **kwargs) -> dict:
        return self._request(method, path, **kwargs).json()

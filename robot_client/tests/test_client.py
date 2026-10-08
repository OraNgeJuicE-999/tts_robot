"""Offline tests: the client against a fake server (httpx.MockTransport)."""
import json

import httpx
import pytest

from robot_client import RobotClient, RobotClientError


def make_client(handler, token=""):
    return RobotClient("http://robot", token=token, transport=httpx.MockTransport(handler))


def test_say_and_wait_until_arrived():
    states = iter(["running", "running", "arrived"])
    seen = []

    def handler(req):
        seen.append((req.method, req.url.path, req.content))
        if req.url.path == "/v1/commands":
            return httpx.Response(200, json={"task_id": "t1", "state": "running"})
        return httpx.Response(200, json={"task_id": "t1", "state": next(states)})

    with make_client(handler) as robot:
        task = robot.wait(robot.say("go to the loading bay"), poll=0)
    assert task["state"] == "arrived"
    assert json.loads(seen[0][2]) == {"text": "go to the loading bay"}


def test_navigate_sends_goal_bridge_json_and_token():
    def handler(req):
        assert req.headers["Authorization"] == "Bearer s3cret"
        assert json.loads(req.content) == {
            "command": {"command_name": "navigate", "parameters": {"destination": "TOP_LEFT"}}}
        return httpx.Response(200, json={"task_id": "t2", "state": "running"})

    with make_client(handler, token="s3cret") as robot:
        assert robot.navigate("TOP_LEFT")["task_id"] == "t2"


def test_capture_returns_jpeg_and_pose():
    def handler(req):
        assert req.url.params["max_width"] == "320"
        return httpx.Response(200, content=b"\xff\xd8jpeg\xff\xd9", headers={
            "content-type": "image/jpeg", "X-Robot-Pose": '{"x": 1.0, "y": 2.0, "yaw": 0.5}',
            "X-Frame-Age": "0.05", "X-Frame-Stamp": "12.5"})

    with make_client(handler) as robot:
        frame = robot.capture(max_width=320)
    assert frame.jpeg.startswith(b"\xff\xd8") and frame.pose == {"x": 1.0, "y": 2.0, "yaw": 0.5}
    assert frame.age_s == pytest.approx(0.05)


def test_errors_carry_status_and_detail():
    def handler(req):
        return httpx.Response(503, json={"detail": "no fresh camera frame"})

    with make_client(handler) as robot, pytest.raises(RobotClientError) as err:
        robot.capture()
    assert err.value.status_code == 503 and "no fresh camera frame" in str(err.value)


def test_sweep_sends_rooms():
    def handler(req):
        assert json.loads(req.content) == {"command": {"command_name": "sweep", "parameters": {
            "rooms": ["production", "storage"], "keep_order": False}}}
        return httpx.Response(200, json={"task_id": "t3", "state": "running"})

    with make_client(handler) as robot:
        assert robot.sweep(["production", "storage"])["task_id"] == "t3"

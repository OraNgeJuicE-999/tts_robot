# robot-client

Drive the simulated leatherback robot from another computer: send commands,
follow their progress, pull camera frames, and reset the simulator. Plain
Python (only `httpx`), no ROS, no UI — import it into your speech / VLM
pipeline, or use the `robot-client` command to test the link.

```text
 your computer                                 simulator computer
 ─────────────                                 ──────────────────
 your model ──► RobotClient ──HTTP :8000──►  robot_server  ──ROS 2──►  vlm_bridge / goal_bridge
                     ▲                            │                      → A* → DWA → Isaac Sim
                     └──── camera JPEG + status ◄─┘
```

## Install

```bash
python3 -m venv .venv
.venv/bin/pip install -e .            # add '.[test]' for the tests
.venv/bin/pytest                      # offline tests, no server needed
```

Ask the simulator owner for the server URL and token, e.g.
`http://140.96.28.176:8000` and a shared secret.

## Use it from Python

```python
from robot_client import RobotClient

with RobotClient("http://140.96.28.176:8000", token="SECRET") as robot:
    robot.reset()                                # clean start: Isaac Sim + navigation stack

    task = robot.say("go to the loading bay")    # natural language -> vlm_bridge -> goal_bridge
    task = robot.wait(task)                      # blocks until the task finishes
    print(task["state"], task["interpreted_command"], task["goals"])

    frame = robot.capture(max_width=640)         # JPEG of what the robot sees right now
    vlm_input = frame.jpeg                       # + frame.pose = where it was taken
```

| Method | What it does |
|---|---|
| `say(text)` | instruction text → the server's `vlm_bridge` turns it into a robot command |
| `navigate(name)` | go to a named location (bypasses the VLM) |
| `run_course(name)` | drive a named course: `"quick_survey"` (every room once), `"full_survey"` (every room swept), `"sweep_production"` (one room swept) |
| `sweep(rooms)` | sweep one or more rooms: `sweep("production")`, `sweep(["production", "storage"])`, `sweep("all")` — rooms are visited in an efficient order unless `keep_order=True` |
| `command(dict)` | any raw robot command, as `goal_bridge` reads it |
| `wait(task)` | poll until the task is final, return it |
| `task(id)`, `status()` | progress without blocking |
| `capture()` | latest camera frame → `Frame(jpeg, pose, age_s, stamp)` |
| `stop()` | stop the robot, cancel the task |
| `reset(reload_scene=False)` | reset Isaac Sim **and** restart the navigation stack + RViz; returns a per-step report |
| `health()` | is the server / navigation stack / simulator control up |

### Task states

A task starts `running` and ends in one of:

- `arrived` — the robot reached the (last) goal
- `no_goal` — the command produced no navigation goal (unknown place, or the VLM did not return a navigation command); see `detail`
- `failed` — timed out on the way
- `cancelled` — `stop()`, a `reset()`, or a newer command replaced it

`task["goals"]` lists every goal pose the server's bridges produced (several for a course or sweep), `task["goals_reached"]` how many were reached.

### Factory rooms

`ASSEMBLY`, `WAREHOUSE`, `LOADING_BAY`, `STORAGE`, `OFFICE`, `BREAK_ROOM`, `MEDICAL`, `MEETING`, `PRODUCTION`, `MACHINE_SHOP`, `SHIPPING`, `HEAVY_STORES` (+ `START`). `navigate(room)` goes to the room's starting point; `sweep(room)` starts there, drives all around the room and comes back to it.

### Camera frames

`capture()` only ever returns a **fresh** frame (default: newer than 1 s). If the simulation is paused or still resetting it raises `RobotClientError` with `status_code == 503` instead of handing you an old picture. Capture after `wait()` returns `arrived` to see the destination.

### Reset

`reset()` takes ~20–60 s and blocks. On the simulator machine it stops the navigation launch (including RViz), resets the simulation to its start state, presses play, waits for the robot at its spawn point, starts the launch again and tells localisation where the robot is. `reload_scene=True` reopens the scene file instead (slower; use it if the scene itself was changed). Check `result["ok"]`; `result["steps"]` says which step failed.

## Command line

```bash
export ROBOT_SERVER_URL=http://140.96.28.176:8000 ROBOT_SERVER_TOKEN=SECRET
robot-client health
robot-client reset
robot-client say "go to the loading bay" --wait --capture view.jpg
robot-client navigate PRODUCTION --wait
robot-client sweep production storage --wait
robot-client course quick_survey
robot-client capture view.jpg
robot-client stop
```

(`python -m robot_client ...` works too, without installing.)

`examples/command_and_look.py` is the whole loop in one script: reset → instruction → wait → capture.

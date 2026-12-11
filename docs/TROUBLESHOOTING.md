# Troubleshooting and known issues

## The robot circles, stands still, or ignores goals after Isaac Stop → Play

Every Stop → Play restarts Isaac's clock at 0. A nav stack that was already running then drops
all new transforms (`TF_OLD_DATA`). **Fix:** stop the nav stack, then start it again and re-run
`set_initial_pose`. Always: Stop → wait a few seconds → Play → start the stack.

## `set_initial_pose` says "no /initialpose subscriber" / the robot isn't localized

AMCL isn't running. Start the localization launch (or `start_*_nav.sh`) first, then run
`set_initial_pose` again. (Before 2026-12-11 this case crashed with *"Executor is already
spinning"*; that's fixed.)

## The robot doesn't move for up to a minute after a goal

The A\* planner is single-threaded Python; cross-building routes take 20-60 s to plan. Wait, and
don't resend the goal (each resend restarts the planning).

## "No path found" / A\* can't plan right at the start

A\* can't start from inside its own obstacle padding (when the robot sits very close to a wall
or rack). Drive it out a little (`teleop_keyboard`, or a 2D Goal Pose into open space). The
inspection UI backs out automatically.

## A course stalls with "Path smoothing produced an empty path"

Happens when the next goal is the robot's current position (e.g. a sweep starting where the
robot already stands). Send the next command by hand.

## Assembly sweep / `full_survey` gets stuck under a conveyor

Near sweep point `ASSEMBLY_SW02` the robot gets trapped under Assembly's south belt (the 2D
map shows only the belt's legs, and DWA cuts the corner). Avoid `sweep_assembly` and
`full_survey` in demos. Route fixes live in `jetracer/make_factory_locations.py` (`ROUTE_FIXES`);
check with `draw_survey_routes.py`.

## DWA warns "TF lookup failed ... extrapolation into the future"

It drops about 4 lidar scans a minute this way, on the car and the dog. Harmless.

## Wrong map / rooms in the wrong place

The launch defaults are the factory map `maps/factory_with_objects01.yaml` and
`config/locations_factory.json`. They must match: room positions were measured on that map.
After a new map, re-run `make_factory_locations.py` and `colcon build`
([02_BUILD_A_MAP.md](02_BUILD_A_MAP.md)). After **any** edit under `ttsnav_ws/src`, run
`colcon build`: the stack runs from `ttsnav_ws/install/`.

## Two projects fighting over the robot

Another ROS 2 project on domain 0 (e.g. `jetracer_nav`, which also has a package called
`jetracer_navigation`) will see the same topics. Run only one, or use a separate
`ROS_DOMAIN_ID` in every terminal and for Isaac Sim.

## Inspection demo

| Symptom | Cause / fix |
|---|---|
| UI shows *"vision service unavailable"*, or every sentence is refused / *hold_position* | The AI server's VLM or language model is down, even if `/health` says ok. Ask the AI server owner. |
| A sentence is refused but the server is fine | The parser is strict. Use a tested sentence ([05_INSPECTION_DEMO.md](05_INSPECTION_DEMO.md#sentences)) or rehearse first. |
| dog-client says "unavailable" | No control program is polling it: start the UI (or the adapter). |
| The recorded video is **black** | Wayland desktop and the UI window isn't under XWayland. Open it with `open_ui_window.sh` (or the test runners), not your own browser. |
| Recording shows the whole screen | The recorder couldn't find the window titled "Factory Inspection". Open it with `open_ui_window.sh` and don't minimise it. |
| `start_inspection_demo.sh` seems to hang when its output is piped | Its background services keep the pipe open. Run it directly in a terminal. |
| *"usage: start_inspection_demo.sh car\|dog"* | Say which robot: `start_inspection_demo.sh car` or `... dog`. |
| The UI shows a VLM answer of *U* ("can't tell") as "no" | The server's newer per-finding `decision` field (D/N/U) isn't fully shown by the UI yet. Check `results.csv` / the frame JSON for the real decision. |

## `robot_client say` returns `no_goal`

`vlm_bridge` calls the AI server's text endpoint `http://140.96.96.16:8080`, which (as of
2026-11-23) answers *401 missing or wrong API key*. Ask the AI server owner for a key / the right
endpoint. `navigate`, `sweep`, `course`, `capture` and `reset` don't use it.

## Robot dog only

| Symptom | Cause / fix |
|---|---|
| The dog doesn't stand up / falls | Physics must be PhysX at 200 Hz, as `factory_dog.usda` sets it. Don't use the Newton engine. |
| Isaac crashes opening `factory_dog.usda` after the factory scene was changed | A saved camera in `factory.usda` points at the (switched-off) car. Rebuild the dog scene: `~/isaac_sim/bin/python3.12 -I jetracer/build_factory_dog_usda.py`. |
| The dog bumps into low objects | Its lidar can't see below ~0.3 m within ~1 m (mounted 0.6 m up, ±15° vertical field). Known limitation. |
| Everything is slower than with the car | Expected: the walking policy needs 200 Hz physics, so the sim runs at about 0.6-0.7× real time. |

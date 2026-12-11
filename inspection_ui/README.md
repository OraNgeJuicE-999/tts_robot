# Room inspection demo (factory car or robot dog + VLM via dog-client)

Step-by-step guide: [docs/05_INSPECTION_DEMO.md](../docs/05_INSPECTION_DEMO.md). This file has the details.
Wherever this file says "the car", the robot dog works the same way (same topics, same UI).

Web UI on http://127.0.0.1:8095. You enter how many rooms to inspect and which ones
(typed names, exactly the room names: `warehouse`, `loading bay`, `machine shop`, ...).
The car does a full sweep of each room in that order, then returns to START. The frames
sent to the VLM and its answers are shown live.

## Recording checklist

1. Isaac Sim: `jetracer/factory.usda` (car) or `jetracer/factory_dog.usda` (dog) open; press **Stop**,
   then **Play** (robot back at START).
2. `~/tts_robot/inspection_ui/start_inspection_demo.sh car` (or `... dog`)
   Starts dog-client, the matching nav stack (with RViz) and the UI if needed, and localizes the robot.
3. Open http://127.0.0.1:8095. **Type a command** tab: type the sentence, **Send command** (or Enter).
   The sentence goes unchanged to the AI server's language model (Llama-Breeze2-8B), the same
   step an ASR transcript goes through; the rooms it reads are what the car inspects.
   **Pick rooms (test)** tab: the old dropdowns (sends a fixed sentence, checks the parse).

   The parser is deterministic but picky (tested 2026-10-15, `logs/nl_parse_test/`). Works:
   `Please go inspect the warehouse, production, the machine shop and the loading bay.`
   `Go look at the warehouse, production, machine shop and loading bay.`
   Refused (hold_position): "Please inspect the warehouse, then the production hall, ...",
   "Can you check ... for me?", sentences with "then"/"after that", Chinese room lists.
   Rehearse the exact sentence before recording; a refused sentence just shows an error.

   **Demo sentence** (type it exactly; passes with or without the final period,
   capitalised or not, with "!" or an Oxford comma; extra spaces are collapsed by the UI):

       Please go inspect the warehouse, production, the machine shop and the loading bay.

   Breaks it: a missing comma ("warehouse production"), "warehouse and production".
4. Afterwards: `stop_inspection_demo.sh` (leaves Isaac running).

## Recording the UI

1. `~/tts_robot/inspection_ui/open_ui_window.sh` opens the UI in its own 1920x1080 window
   (under XWayland, `--ozone-platform=x11`: on a Wayland desktop a normal window records black)
   (no tabs or address bar, separate browser profile). Record from this window.
2. **Auto-record** (header checkbox, on by default): recording starts when you click into the
   command box (or press Send/Start) and stops about 6 s after the run ends (done / stopped).
   A refused sentence does not stop it, so you can retype. **● Record** starts or stops it by hand.
3. Videos: `~/tts_robot/recordings/inspection_<date>_<time>.mp4` (1920x1080, 30 fps, H.264).

The recorder (`recorder.py`, ffmpeg x11grab) grabs that window by its id, so other windows on
top of it do not appear in the video and it may be moved; do not minimise it. Without that
window it records the browser window showing the page (tabs included), else the whole screen.
Desktop notification banners are muted while recording and switched back on afterwards.

The **Hide / Show** button on the VLM output card hides the VLM's answers and the summary
(remembered by the browser).

dog-client's summary covers its whole session (everything since it started), so for a
clean summary in the video restart dog-client first (`stop_inspection_demo.sh`, then step 2).

Avoid **assembly**: its full sweep still gets stuck under a conveyor (sweep point 2).
The car pauses at the start of long legs while A* plans (shown as "Planning route to ...");
a cross-building leg such as Office -> START takes up to about a minute.

## Extra camera views (display only, never sent to the VLM)

* **Chase camera**: the car's `Camera_Chase`, published as `/chase_rgb` (640x360) by two nodes
  added to the car's `ROS_Sensors` graph.
* **Bird's-eye view**: `/BirdsEyeCam`, 15 m above the car looking straight down, image up =
  the car's start heading. A ScriptNode in `/BirdsEye_Graph` moves it with the car's position
  (not its rotation) every tick; published as `/birdseye_rgb` (960x540).
  The car is always at the centre of the view. Height: `HEIGHT` in the ScriptNode script (and the
  `BIRDSEYE` block of `jetracer/build_factory_usda.py`).

Both are in `jetracer/factory.usda` and the generator. Together they cost about 20% of sim
speed (sim loop ~24 -> ~19 Hz).

## Factory map (left column)

A simple floor plan drawn in the browser (no Isaac cost): the room and hallway rectangles from
`maps/room_boundaries_factory_with_objects01.json`, the car as an arrow (AMCL pose,
`map -> base_link`, polled from `/api/pose` 4x a second), its trail for the current run, the
next stop (amber ring) and START (white ring). Picked rooms are dashed (to do), blue (current)
or green (done). Click the map to enlarge it. Data: `/api/map.json`.

## How it fits together

```
UI (browser) --text--> inspection_ui.py --"inspect warehouse and office"--> dog-client :8090
                                                                              |  AI server
                                                                              v  (LLM parse, VLM)
   dog-client hands out one room at a time  <---- navigation_target WAREHOUSE --
   inspection_ui.py drives the room sweep (ROS: /robot_command navigate, one stop at a time)
   while inside that room: /rgb frame every 4 s --> dog-client --> VLM analysis --> UI
   whole room swept --> report "arrived" --> dog-client waits for the analyses --> next room
   last room done --> car drives back to START; dog-client's summary is shown
```

* `inspection_ui.py` - FastAPI page + ROS node; is dog-client's control and camera
  program (dog-client `docs/http-integration.md`). Routes come from
  `locations_factory.json` courses `sweep_<room>`, with the TRANSIT detours of
  `jetracer/make_factory_locations.py`. Room membership for frames comes from
  `jetracer/where_am_i.py`.
* Safety: Stop button (also dog-client's console stop), stops a leg after 60 s without
  progress, never re-sends a goal while A* is still planning, cancels late plans for old
  goals, backs the car out of A*'s obstacle padding (A* cannot plan from inside it).
* dog-client: `~/tts_robot/dog-client-6527b3f` = upstream main 6527b3f (pulled 2026-10-16),
  which has the optional `location` form field on `/bridge/v1/images` built in (forwarded to
  the AI server's `location` slot of the image upload). Own venv, `config.toml` with
  `[audio] enabled = false`, `navigation.kind = "http"`. Older copies kept: `dog-client-location`
  (77df75d + my own location patch, same behaviour) and `dog-client-77df75d` (unpatched).
* Each frame goes to the VLM with its room twice: burned into the image (banner, also what the
  UI shows) and as `location` text, e.g. `Hall C - Loading Bay, map position (12.3, -4.1) m`.

Measured on 2026-10-14: text command parsed in ~0.6 s; each frame analysed in 1.8-4 s.

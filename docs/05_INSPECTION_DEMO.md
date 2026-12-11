# 5. Inspection demo (web UI + VLM)

The demo used for the test recordings. You type one sentence such as *"Please go inspect the
warehouse and the loading bay."* The AI server's language model picks the rooms, the robot
(car or dog) **sweeps each room**, and every camera frame it sends to the VLM is shown live
with the VLM's verdict (flames, smoke, toppled equipment, fallen objects, liquid). At the end
the robot returns to START and dog-client shows a summary.

```
 browser :8095 ──sentence──▶ inspection_ui ──▶ dog-client :8090 ──▶ AI server (language model, VLM)
                                 │   ▲              one room at a time ◀──┘
              /robot_command ◀───┘   └── /rgb frames every 4 s, VLM answers
                (sweep stop by stop)
```

The inspection UI (`inspection_ui/inspection_ui.py`) is the program that drives the robot for
dog-client: a FastAPI web page plus a ROS 2 node. It replaces the simpler `dog_bridge_adapter`
of Option B: it sweeps rooms instead of only visiting their pins, labels each frame with the
room, has a Stop button, shows the map, and can record the screen.

## Needs

- Setup done ([01_SETUP.md](01_SETUP.md)), **dog-client installed** (§1.4) and the **AI server up**.
- Only one program may drive dog-client: **don't run `dog_bridge_adapter` at the same time.**

## Run it

1. **Isaac Sim:** open `jetracer/factory.usda` (car) or `jetracer/factory_dog.usda` (dog).
   Press **Stop**, wait a few seconds, press **Play**. The robot must be at START.
2. **Start the demo** (starts dog-client, the nav stack with RViz, localizes, starts the UI;
   each part only if it isn't already running):

   ```bash
   ~/tts_robot/inspection_ui/start_inspection_demo.sh car      # or:  ... dog
   ```

   Check the printed `robot pose`. If it says *NOT LOCALIZED*, do Stop → Play in Isaac and run
   the script again.
3. **Open the UI:** http://127.0.0.1:8095, or `~/tts_robot/inspection_ui/open_ui_window.sh` for
   the clean 1920×1080 window that gets recorded.
4. **Type a command** tab: type the sentence, press **Send command** (or Enter).
5. **Stop:** the red **Stop** button in the UI. Afterwards stop everything with:

   ```bash
   ~/tts_robot/inspection_ui/stop_inspection_demo.sh     # leaves Isaac running
   ```

**Before the next run:** Isaac Stop → Play, then `stop_inspection_demo.sh` and
`start_inspection_demo.sh car|dog` again (the nav stack must restart after Stop/Play).

## Sentences

The AI server's language model reads the sentence. It refuses anything it finds ambiguous
(the robot then holds position and the UI shows an error). Tested and working:

- `Please go inspect the warehouse and the loading bay.`  → WAREHOUSE, LOADING_BAY
- `Please go inspect the warehouse, production, the machine shop and the loading bay.`

Room names to use: *assembly, warehouse, loading bay, storage, office, break room, medical,
meeting, production, machine shop, shipping, heavy stores.* **Rehearse a new sentence once before
recording.** The **Pick rooms (test)** tab has dropdowns that send a fixed sentence.

**What's in the rooms:** the **Loading Bay has a tipped-over forklift on fire** (behind cones),
which the VLM should flag as flames/smoke. **Medical** has a person lying on the floor. **Avoid
Assembly**: its full sweep gets stuck under a conveyor (see TROUBLESHOOTING).

## Recording

- **Auto-record** (checkbox in the header, on by default): starts when you click into the
  command box and stops ~6 s after the run ends. **● Record** starts/stops it by hand.
- Videos: `~/tts_robot/recordings/inspection_<date>_<time>.mp4` (1920×1080, 30 fps).
- The recorder grabs the UI window by its X11 id, so windows on top of it don't show. Don't
  minimise it.
- **Wayland desktops:** Ubuntu's default session is Wayland, where this kind of capture records a
  **black video** for normal windows. `open_ui_window.sh` and the test runners therefore start
  Chromium with `--ozone-platform=x11` (it runs under XWayland and can be captured). If you open
  the UI in your own browser instead, the recording will be black on Wayland.

## Recorded test runs (fully automatic)

The runner restarts the nav stack and dog-client (clean summary), localizes, opens the UI
window, types the sentence like a person, records, and saves every VLM frame and answer:

```bash
# Isaac: Stop -> Play first, and start_inspection_demo.sh car|dog must be running
cd ~/tts_robot/test_recordings
.venv/bin/python run_test_car.py car_test01
.venv/bin/python run_test_dog.py dog_test01 "Please go inspect the warehouse and the loading bay."
```

Output in `test_recordings/<name>/`: `recordings/*.mp4`, and `VLM/` with every frame as sent,
its answer, `results.csv` and an `index.html` to browse them. The car runner's default sentence
is the four-room one; the dog runner's is warehouse + loading bay.

More detail on the UI (camera panels, map, how it drives the sweeps): [inspection_ui/README.md](../inspection_ui/README.md).

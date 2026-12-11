"""One recorded rehearsal run of the inspection demo -- ROBOT DOG version (copy of run_test_car.py).

    ~/tts_robot/test_recordings/.venv/bin/python run_test_dog.py dog_test01 ["sentence"]

Differences from run_test_car.py: restarts the DOG nav stack (start_dog_nav.sh /
full_dog_launch.py) instead of the car's, and the sentence can be given as argument 2.

Before: Isaac Sim playing factory_dog.usda with the dog at START (Stop, then Play), nav stack
and inspection UI running (inspection_ui/start_inspection_demo.sh).

Does: restarts dog-client (clean summary), localizes the car, opens the UI window
(open_ui_window.sh profile, with a DevTools port), types the rehearsal sentence into the
command box like a person and presses Enter (auto-record starts on the click into the box),
then follows the run and saves every frame sent to the VLM with its answer.

Output: test_recordings/<name>/recordings/  the screen recording of the UI window
        test_recordings/<name>/VLM/          frame_NNN.jpg (exactly as sent) + frame_NNN.json,
                                             results.csv, index.html, state.json, summary.json
"""
import csv
import html
import json
import os
import random
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import httpx
import websocket

# warehouse + loading bay (the tipped, burning forklift); parse-tested 2026-11-23 -> [WAREHOUSE, LOADING_BAY]
SENTENCE = sys.argv[2] if len(sys.argv) > 2 else "Please go inspect the warehouse and the loading bay."
UI = "http://127.0.0.1:8095"
BRIDGE = "http://127.0.0.1:8090"
CDP_PORT = 9223
HOME = Path.home()
DOG_CLIENT = HOME / "tts_robot" / "dog-client-6527b3f"
PROFILE = HOME / "tts_robot" / "inspection_ui" / "browser_profile"
ROS_ENV = f"source /opt/ros/jazzy/setup.bash && source {HOME}/tts_robot/ttsnav_ws/install/setup.bash"
RUN_TIMEOUT_S = 50 * 60

http = httpx.Client(timeout=30)


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def pids(match):
    """PIDs whose command line contains `match` (never this process)."""
    out = subprocess.run(["ps", "-eo", "pid=,args="], capture_output=True, text=True).stdout
    me = os.getpid()
    return [int(l.split(None, 1)[0]) for l in out.splitlines()
            if match in l and int(l.split(None, 1)[0]) != me and "run_test_" not in l]


def wait_for(fn, timeout, step=1.0, what="condition"):
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            v = fn()
            if v:
                return v
        except Exception:
            pass
        time.sleep(step)
    raise RuntimeError(f"timed out waiting for {what}")


def state():
    return http.get(f"{UI}/api/state").json()


# -- setup
def restart_dog_client():
    for p in pids(".venv/bin/inspection-dog"):
        os.kill(p, signal.SIGTERM)
    wait_for(lambda: not pids(".venv/bin/inspection-dog"), 20, what="dog-client to exit")
    logf = open(HOME / "tts_robot" / "logs" / f"dog_client_{time.strftime('%Y%m%d_%H%M')}.log", "w")
    subprocess.Popen([".venv/bin/inspection-dog", "--config", "config.toml"], cwd=DOG_CLIENT,
                     stdout=logf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
    st = wait_for(lambda: http.get(f"{BRIDGE}/bridge/v1/status").json(), 60, what="dog-client")
    wait_for(lambda: http.get(f"{BRIDGE}/bridge/v1/status").json().get("ready"), 60, what="dog-client ready")
    log(f"dog-client restarted, session {http.get(f'{BRIDGE}/bridge/v1/status').json().get('session_id')}")
    return st


def restart_nav():
    """Isaac Stop/Play restarts sim time at 0; A*/DWA then drop every new transform as
    TF_OLD_DATA. A fresh nav stack (with RViz) avoids that."""
    out = subprocess.run(["ps", "-eo", "pid=,pgid=,args="], capture_output=True, text=True).stdout
    groups = {int(l.split()[1]) for l in out.splitlines() if "ros2 launch jetracer_navigation full_launch.py" in l
              or "ros2 launch jetracer_navigation full_dog_launch.py" in l}
    own = os.getpgid(0)
    for g in groups - {own}:
        os.killpg(g, signal.SIGINT)
    wait_for(lambda: not pids("lib/jetracer_navigation/goal_bridge") and not pids("nav2_amcl/amcl"), 40, what="nav stack to exit")
    logf = open(HOME / "tts_robot" / "logs" / f"nav_{time.strftime('%Y%m%d_%H%M')}.log", "w")
    subprocess.Popen(["bash", str(HOME / "tts_robot" / "start_dog_nav.sh")], stdout=logf,
                     stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
    wait_for(lambda: pids("lib/jetracer_navigation/goal_bridge") and pids("nav2_amcl/amcl"), 90, 2, "nav stack")
    time.sleep(8)
    log("dog nav stack restarted")


def localize():
    for attempt in range(6):
        subprocess.run(["bash", "-c", f"{ROS_ENV} && timeout 15 ros2 run jetracer_navigation set_initial_pose"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(4)
        w = state().get("where")
        if w and abs(w["x"]) < 0.6 and abs(w["y"]) < 0.6:
            log(f"car localized at START: map ({w['x']}, {w['y']}) {w['name']}")
            return w
        log(f"  localize attempt {attempt + 1}: where={w}")
    raise RuntimeError("car not localized at START (is Isaac playing, car at START?)")


class Page:
    """The UI window, driven through the Chrome DevTools protocol."""

    def __init__(self):
        if not self._target():
            for p in pids(str(PROFILE)):                    # a window without the DevTools port
                try:
                    os.kill(p, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            time.sleep(2)
            PROFILE.mkdir(parents=True, exist_ok=True)
            # --ozone-platform=x11: on a Wayland desktop Chromium otherwise opens a native Wayland
            # window, which the recorder's ffmpeg x11grab cannot see (the video comes out black);
            # under XWayland the recorder finds and grabs the window by id as on an X11 desktop.
            subprocess.Popen(["chromium", "--ozone-platform=x11", f"--user-data-dir={PROFILE}", f"--app={UI}/",
                              "--window-size=1920,1080", "--window-position=80,40",
                              f"--remote-debugging-port={CDP_PORT}", "--no-first-run",
                              "--no-default-browser-check", "--disable-notifications",
                              "--hide-crash-restore-bubble"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL,
                             start_new_session=True)
        target = wait_for(self._target, 40, what="UI window (DevTools)")
        self.ws = websocket.create_connection(target["webSocketDebuggerUrl"], timeout=20, suppress_origin=True)
        self.n = 0

    @staticmethod
    def _target():
        try:
            targets = httpx.get(f"http://127.0.0.1:{CDP_PORT}/json", timeout=3).json()
        except httpx.HTTPError:
            return None                                     # no window with the DevTools port yet
        for t in targets:
            if t.get("type") == "page" and t.get("url", "").startswith(UI):
                return t
        return None

    def call(self, method, **params):
        self.n += 1
        self.ws.send(json.dumps({"id": self.n, "method": method, "params": params}))
        while True:
            msg = json.loads(self.ws.recv())
            if msg.get("id") == self.n:
                if "error" in msg:
                    raise RuntimeError(f"{method}: {msg['error']}")
                return msg.get("result", {})

    def js(self, expr):
        return self.call("Runtime.evaluate", expression=expr, returnByValue=True).get("result", {}).get("value")

    def reload(self):
        self.call("Page.navigate", url=f"{UI}/")
        wait_for(lambda: self.js("document.readyState") == "complete" and self.js("!!document.getElementById('cmdText')"),
                 30, 0.5, "page load")
        time.sleep(2)

    def normal_size(self):
        win = self.call("Browser.getWindowForTarget")["windowId"]
        self.call("Browser.setWindowBounds", windowId=win, bounds={"windowState": "normal"})
        time.sleep(0.5)
        self.call("Browser.setWindowBounds", windowId=win, bounds={"width": 1920, "height": 1080})  # as in test01

    def type_command(self, text):
        self.normal_size()
        self.call("Page.bringToFront")
        self.js("localStorage.setItem('inspectMode','text'); localStorage.setItem('autoRec','1');"
                "localStorage.setItem('vlmHidden','0')")
        self.reload()
        self.js("document.getElementById('cmdText').value=''; document.getElementById('cmdText').focus()")
        time.sleep(1.5)                                     # focus -> auto-record starts
        if not http.get(f"{UI}/api/record").json().get("recording"):
            http.post(f"{UI}/api/record/start", json={"auto": True})   # focus event lost (window not focused)
        wait_for(lambda: http.get(f"{UI}/api/record").json().get("recording"), 10, 0.3, "recording to start")
        time.sleep(2.0)                                     # a moment of the empty page on video
        for ch in text:
            self.call("Input.insertText", text=ch)
            time.sleep(random.uniform(0.05, 0.13) + (0.25 if ch in ",." else 0))
        time.sleep(1.2)
        for kind in ("keyDown", "keyUp"):
            self.call("Input.dispatchKeyEvent", type=kind, key="Enter", code="Enter",
                      windowsVirtualKeyCode=13, nativeVirtualKeyCode=13)


# -- saving VLM pairs
class Saver:
    def __init__(self, vlm_dir):
        self.dir = vlm_dir
        self.saved = {}                                     # capture_id -> index

    def poll(self, st):
        for f in st.get("frames", []):
            cid = f["capture_id"]
            if cid in self.saved or f.get("status") in ("PENDING", "UPLOADING"):
                continue
            jpg = http.get(f"{UI}/api/frame/{cid}.jpg")
            if jpg.status_code != 200:
                continue
            i = len(self.saved) + 1
            (self.dir / f"frame_{i:03d}.jpg").write_bytes(jpg.content)
            (self.dir / f"frame_{i:03d}.json").write_text(json.dumps({"index": i, **f}, indent=2, ensure_ascii=False))
            self.saved[cid] = i

    def write_index(self):
        rows = []
        for cid, i in sorted(self.saved.items(), key=lambda kv: kv[1]):
            f = json.loads((self.dir / f"frame_{i:03d}.json").read_text())
            a = (f.get("result") or {}).get("analysis") or {}
            detected = [x["target"] for x in a.get("findings", []) if x.get("detected")]
            rows.append({"index": i, "file": f"frame_{i:03d}.jpg", "room": f.get("room"),
                         "location": f.get("location"), "sent_at": f.get("sent_at"),
                         "reply_s": f.get("seconds"), "status": f.get("status"),
                         "verdict": a.get("status"), "detected": "; ".join(detected),
                         "scene_description": a.get("scene_description", "")})
        with open(self.dir / "results.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]) if rows else ["index"])
            w.writeheader()
            w.writerows(rows)
        cards = "\n".join(
            f'<div class="c"><img src="{r["file"]}" loading="lazy"><p><b>#{r["index"]} {html.escape(str(r["room"]))}</b>'
            f' · {r["sent_at"][11:19] if r["sent_at"] else ""} · {r["reply_s"]} s · {html.escape(str(r["verdict"]))}'
            f'{" · <span class=d>" + html.escape(r["detected"]) + "</span>" if r["detected"] else ""}</p>'
            f'<p>{html.escape(r["scene_description"])}</p></div>' for r in rows)
        (self.dir / "index.html").write_text(
            "<!doctype html><meta charset=utf-8><title>VLM pairs</title><style>body{font:14px system-ui;"
            "background:#111;color:#ddd;margin:16px}.g{display:grid;grid-template-columns:repeat(auto-fill,"
            "minmax(380px,1fr));gap:12px}.c{background:#1c1c1c;border-radius:8px;padding:8px}img{width:100%;"
            "border-radius:6px}.d{color:#f66}p{margin:6px 2px}</style>"
            f"<h1>VLM input / output pairs ({len(rows)})</h1><div class=g>{cards}</div>")
        return rows


def main():
    name = sys.argv[1]
    root = HOME / "tts_robot" / "test_recordings" / name
    rec_dir, vlm_dir = root / "recordings", root / "VLM"
    rec_dir.mkdir(parents=True, exist_ok=True)
    vlm_dir.mkdir(parents=True, exist_ok=True)
    log(f"== {name}: '{SENTENCE}'")

    st = state()
    if st["stage"] in ("parsing", "inspecting", "returning"):
        raise SystemExit("an inspection is already running")
    restart_nav()
    restart_dog_client()
    localize()

    page = Page()
    t_start = time.time()
    page.type_command(SENTENCE)
    log("sentence typed, Enter pressed")

    begun = wait_for(lambda: (lambda s: s if s.get("transcript") == SENTENCE and s["stage"] != "done"
                                         and s.get("started_at") and s["started_at"] >= time.strftime(
                                             "%Y-%m-%dT%H:%M:%S", time.localtime(t_start - 1)) else None)(state()),
                     60, 0.5, "the UI to start this run")
    log(f"run started at {begun['started_at']} (stage {begun['stage']})")
    saver = Saver(vlm_dir)
    last_note, end_stage = None, None
    while time.time() - t_start < RUN_TIMEOUT_S:
        st = state()
        saver.poll(st)
        note = (st["stage"], st.get("room"), st.get("stop_index"), st.get("planning"))
        if note != last_note and st["stage"] != "parsing":
            log(f"  {st['stage']:10s} room={st.get('room')} stop {st.get('stop_index')}/{len(st.get('stops') or [])}"
                f"{' (planning)' if st.get('planning') else ''}  frames={len(st.get('frames', []))}")
            last_note = note
        if st["stage"] in ("done", "error", "stopped"):
            end_stage = st["stage"]
            break
        time.sleep(2)
    else:
        log("run timed out -- stopping the car")
        http.post(f"{UI}/api/stop")
        end_stage = "timeout"

    time.sleep(8)                                           # last answers + summary
    st = state()
    saver.poll(st)
    (vlm_dir / "state.json").write_text(json.dumps(st, indent=2, ensure_ascii=False))
    (vlm_dir / "summary.json").write_text(json.dumps(st.get("summary"), indent=2, ensure_ascii=False))
    rows = saver.write_index()

    rec = wait_for(lambda: (lambda r: r if not r["recording"] else None)(http.get(f"{UI}/api/record").json()),
                   60, 1, "recording to stop") if end_stage != "timeout" else http.post(f"{UI}/api/record/stop").json()
    video = None
    if rec.get("last_file") and Path(rec["last_file"]).exists():
        video = rec_dir / Path(rec["last_file"]).name
        shutil.move(rec["last_file"], video)

    done = [r for r in rows if r["reply_s"] is not None and r["status"] == "COMPLETED"]
    report = {
        "name": name, "sentence": SENTENCE, "end_stage": end_stage, "error": st.get("error"),
        "parsed": ((st.get("parsed") or {}).get("action") or {}).get("parameters", {}).get("destinations"),
        "parse_s": (st.get("parsed") or {}).get("seconds"),
        "started_at": st.get("started_at"), "finished_at": st.get("finished_at"),
        "minutes": round((time.time() - t_start) / 60, 1), "skipped": st.get("skipped"),
        "frames_saved": len(rows), "frames_completed": len(done),
        "avg_reply_s": round(sum(r["reply_s"] for r in done) / len(done), 2) if done else None,
        "max_reply_s": max((r["reply_s"] for r in done), default=None),
        "verdicts": {v: sum(1 for r in rows if r["verdict"] == v) for v in {r["verdict"] for r in rows}},
        "frames_with_detection": [r["index"] for r in rows if r["detected"]],
        "video": str(video) if video else None,
    }
    (root / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    log("REPORT " + json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()

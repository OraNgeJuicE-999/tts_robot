"""Screen recorder for the inspection UI (X11 + ffmpeg x11grab).

Records only the UI's own window: the chromeless window opened by open_ui_window.sh
(title exactly "Factory Inspection"), grabbed by window id, so windows covering it do not
show up in the video (it must not be minimised). Falls back to the screen region of a
browser window showing the page, then to the whole screen. Videos go to ~/tts_robot/recordings/inspection_<time>.mp4.
GNOME notification banners are muted while recording and restored afterwards.
"""
import os
import re
import signal
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

PAGE_TITLE = "Factory Inspection"
OUT_DIR = Path.home() / "tts_robot" / "recordings"
BANNER_FILE = OUT_DIR / ".show_banners_before_recording"   # survives a crash mid-recording
FPS = 30


def find_window(title=PAGE_TITLE):
    """(x, y, w, h, description, window_id or None) of the window to record, or None."""
    try:
        tree = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    app, best = [], None
    for line in tree.splitlines():
        m = re.search(r'(0x[0-9a-f]+) "(.*?)":\s*\("(.*?)" "(.*?)"\)\s+(\d+)x(\d+)[+-]-?\d+[+-]-?\d+\s+\+(-?\d+)\+(-?\d+)', line)
        if not m:
            continue
        wid, name, cls = m.group(1), m.group(2), m.group(4)
        w, h, x, y = map(int, m.groups()[4:])
        if w < 400 or h < 300 or "mutter" in cls:            # skip the window manager's frame (title bar, shadow)
            continue
        if name == title:                                   # the --app window: page only
            app.append((w * h, (x, y, w, h, "UI window", wid)))
        elif name.startswith(title) and best is None:       # a browser tab showing the page
            best = (x, y, w, h, f"browser window ({name})", None)
    return min(app)[1] if app else best


def screen_size():
    out = subprocess.run(["xwininfo", "-root"], capture_output=True, text=True, timeout=5).stdout
    w = int(re.search(r"Width:\s*(\d+)", out).group(1))
    h = int(re.search(r"Height:\s*(\d+)", out).group(1))
    return w, h


class Recorder:
    def __init__(self, display=None):
        self.display = display or os.environ.get("DISPLAY", ":0")
        self.lock = threading.Lock()
        self.proc = None
        self.path = None
        self.started = None
        self.auto = False
        self.region = None
        self.error = None
        self.banners = None           # GNOME show-banners value to restore
        self.last_file = None
        if BANNER_FILE.exists():      # a previous run died while recording: undo its mute
            self.banners = BANNER_FILE.read_text().strip()
            self._restore_banners()

    # -- notifications
    def _mute_banners(self):
        try:
            cur = subprocess.run(["gsettings", "get", "org.gnome.desktop.notifications", "show-banners"],
                                 capture_output=True, text=True, timeout=3).stdout.strip()
            if cur in ("true", "false"):
                self.banners = cur
                OUT_DIR.mkdir(parents=True, exist_ok=True)
                BANNER_FILE.write_text(cur)
                subprocess.run(["gsettings", "set", "org.gnome.desktop.notifications", "show-banners", "false"],
                               timeout=3)
        except (OSError, subprocess.TimeoutExpired):
            self.banners = None

    def _restore_banners(self):
        if self.banners is not None:
            try:
                subprocess.run(["gsettings", "set", "org.gnome.desktop.notifications", "show-banners",
                                self.banners], timeout=3)
            except (OSError, subprocess.TimeoutExpired):
                pass
            self.banners = None
            BANNER_FILE.unlink(missing_ok=True)

    # -- control
    def start(self, auto=False):
        with self.lock:
            if self.proc and self.proc.poll() is None:
                return self.status()
            win = find_window()
            wid = None
            if win and win[5]:                              # grab the window itself, whatever covers it
                x, y, w, h, desc, wid = win
                w, h = w // 2 * 2, h // 2 * 2
            elif win:
                x, y, w, h, desc, _ = win
                sw, sh = screen_size()                      # clip to the screen, even size for H.264
                x, y = max(0, x), max(0, y)
                w, h = min(w, sw - x) // 2 * 2, min(h, sh - y) // 2 * 2
            else:
                (w, h), x, y, desc = screen_size(), 0, 0, "whole screen"
                w, h = w // 2 * 2, h // 2 * 2
            OUT_DIR.mkdir(parents=True, exist_ok=True)
            self.path = OUT_DIR / f"inspection_{datetime.now():%Y%m%d_%H%M%S}.mp4"
            filters = ([f"crop={w}:{h}:0:0"] if wid else []) + (["scale=1920:-2"] if w > 1920 else [])
            vf = ["-vf", ",".join(filters)] if filters else []
            cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                   "-f", "x11grab", "-draw_mouse", "1", "-framerate", str(FPS),
                   *(["-window_id", wid, "-i", self.display] if wid else
                     ["-video_size", f"{w}x{h}", "-i", f"{self.display}+{x},{y}"]),
                   *vf, "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p",
                   "-movflags", "+faststart", str(self.path)]
            self._mute_banners()
            self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                         stderr=open(str(self.path) + ".log", "w"))
            self.started, self.auto, self.error = time.time(), auto, None
            self.region = f"{desc} {w}x{h}+{x}+{y}"
            return self.status()

    def stop(self):
        with self.lock:
            proc = self.proc                                # still "recording" until the file is finished
            if proc and proc.poll() is None:
                try:
                    proc.stdin.write(b"q")                  # lets ffmpeg finish the file properly
                    proc.stdin.flush()
                    proc.wait(timeout=15)
                except (OSError, subprocess.TimeoutExpired):
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        proc.kill()
            self.proc = None
            if proc is not None:
                self.last_file = str(self.path)
                log = Path(str(self.path) + ".log")
                if log.exists() and log.stat().st_size == 0:
                    log.unlink()
            self._restore_banners()
            self.started, self.auto = None, False
            return self.status()

    def status(self):
        running = self.proc is not None and self.proc.poll() is None
        if self.proc is not None and not running and self.error is None:
            self.error = f"ffmpeg exited ({self.proc.returncode}); see {self.path}.log"
        return {"recording": running, "auto": self.auto, "file": str(self.path) if running else None,
                "seconds": round(time.time() - self.started) if running and self.started else 0,
                "region": self.region if running else None, "last_file": self.last_file, "error": self.error}


class AutoStop(threading.Thread):
    """Ends an auto-started recording a few seconds after the inspection run ends.

    A run counts once the mission reached inspecting/returning; a refused sentence
    (error while parsing) does not end it, so the operator can retype."""

    def __init__(self, recorder, get_stage, tail_s=6.0, idle_limit_s=600.0):
        super().__init__(daemon=True)
        self.rec, self.get_stage, self.tail_s, self.idle_limit_s = recorder, get_stage, tail_s, idle_limit_s

    def run(self):
        seen_run, end_t, rec_started = False, None, None
        while True:
            time.sleep(1.0)
            st = self.rec.status()
            if not st["recording"]:
                seen_run, end_t, rec_started = False, None, None
                if self.rec.proc is not None or self.rec.banners is not None:
                    self.rec.stop()                         # ffmpeg died: clean up, restore banners
                continue
            if rec_started != self.rec.started:             # a new recording
                seen_run, end_t, rec_started = False, None, self.rec.started
            if not st["auto"]:
                continue
            stage = self.get_stage()
            if stage in ("inspecting", "returning"):
                seen_run, end_t = True, None
            elif seen_run and stage in ("done", "stopped", "error"):
                end_t = end_t or time.time()
                if time.time() - end_t >= self.tail_s:
                    self.rec.stop()
            elif not seen_run and time.time() - self.rec.started > self.idle_limit_s:
                self.rec.stop()                             # armed but no command was ever sent

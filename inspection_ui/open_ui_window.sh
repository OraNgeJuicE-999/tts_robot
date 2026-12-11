#!/usr/bin/env bash
# Open the inspection UI in its own window: no tabs, no address bar, 1920x1080.
# This is the window the recorder captures (title "Factory Inspection").
#   ~/tts_robot/inspection_ui/open_ui_window.sh [url]
URL="${1:-http://127.0.0.1:8095/}"
PROFILE="$HOME/tts_robot/inspection_ui/browser_profile"     # separate profile: own window, no tabs/extensions
mkdir -p "$PROFILE"
# --ozone-platform=x11: on a Wayland desktop a native Wayland window cannot be recorded
# (recorder.py uses ffmpeg x11grab, the video comes out black); under XWayland it can.
setsid nohup chromium --ozone-platform=x11 --user-data-dir="$PROFILE" --app="$URL" --window-size=1920,1080 --window-position=80,40 \
    --no-first-run --no-default-browser-check --disable-notifications --hide-crash-restore-bubble \
    > /dev/null 2>&1 < /dev/null &
echo "UI window opening ($URL). Keep it in front while recording."

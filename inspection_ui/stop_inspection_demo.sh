#!/usr/bin/env bash
# Stop what start_inspection_demo.sh started (not Isaac Sim), car or dog. The robot is told to stop first.
curl -s -m 3 -X POST http://127.0.0.1:8095/api/stop > /dev/null && echo "robot stopped"
stop_pids() {   # explicit PIDs only, never this shell
    for p in "$@"; do [ "$p" != "$$" ] && kill -TERM "$p" 2>/dev/null; done
}
stop_pids $(pgrep -f "python3 $HOME/tts_robot/inspection_ui/inspection_ui.py") && echo "inspection UI stopped"
stop_pids $(pgrep -f "dog-client-[^/]*/.venv/bin/inspection-dog") && echo "dog-client stopped"
own_pgid=$(ps -o pgid= -p $$ | tr -d ' ')
for p in $(pgrep -f "ros2 launch jetracer_navigation full_(dog_)?launch.py"); do
    g=$(ps -o pgid= -p "$p" | tr -d ' ')
    [ -n "$g" ] && [ "$g" != "$own_pgid" ] && kill -INT -"$g" 2>/dev/null && echo "nav stack stopped"
done
true

"""Command line for the robot server -- handy for testing the link before
wiring RobotClient into a program.

    robot-client --url http://140.96.28.176:8000 --token SECRET health
    robot-client ... say "go to the loading bay" --wait --capture view.jpg
    robot-client ... navigate PRODUCTION --wait
    robot-client ... sweep production storage --wait     (one, two, or more rooms)
    robot-client ... sweep all                           (= course full_survey)
    robot-client ... course quick_survey
    robot-client ... capture view.jpg
    robot-client ... reset [--reload-scene]

--url / --token can also come from $ROBOT_SERVER_URL / $ROBOT_SERVER_TOKEN.
"""

from __future__ import annotations

import argparse
import json
import os
import sys

from .client import RobotClient, RobotClientError


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="robot-client", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--url", default=os.environ.get("ROBOT_SERVER_URL", "http://127.0.0.1:8000"))
    p.add_argument("--token", default=os.environ.get("ROBOT_SERVER_TOKEN", ""))
    sub = p.add_subparsers(dest="cmd", required=True)

    def task_cmd(name, help_, arg, arg_help):
        s = sub.add_parser(name, help=help_)
        s.add_argument(arg, help=arg_help)
        s.add_argument("--wait", action="store_true", help="block until the task finishes")
        s.add_argument("--capture", metavar="FILE.jpg", help="after --wait, save a camera frame")
        return s

    task_cmd("say", "natural-language instruction (goes through vlm_bridge)", "text", "instruction text")
    task_cmd("navigate", "go to a named location", "destination", "name from locations.json")
    task_cmd("course", "drive a named course", "name", "quick_survey, full_survey or sweep_<room>")
    s = sub.add_parser("sweep", help="sweep (drive all around) one or more rooms")
    s.add_argument("rooms", nargs="+", help="room names (e.g. production storage), or: all")
    s.add_argument("--keep-order", action="store_true", help="visit in the given order (default: efficient)")
    s.add_argument("--wait", action="store_true", help="block until the sweep finishes")
    s.add_argument("--capture", metavar="FILE.jpg", help="after --wait, save a camera frame")
    sub.add_parser("status", help="current task and robot pose")
    sub.add_parser("health", help="server / launch / simulator status")
    sub.add_parser("stop", help="stop the robot")
    s = sub.add_parser("capture", help="save the latest camera frame")
    s.add_argument("file")
    s.add_argument("--max-width", type=int, default=640)
    s = sub.add_parser("reset", help="reset Isaac Sim and restart the navigation launch")
    s.add_argument("--reload-scene", action="store_true", help="reopen the scene file (slower, full reset)")
    s.add_argument("--keep-launch", action="store_true", help="don't restart the navigation launch")
    args = p.parse_args(argv)

    def show(obj):
        print(json.dumps(obj, indent=2))

    try:
        with RobotClient(args.url, token=args.token) as robot:
            if args.cmd in ("say", "navigate", "course", "sweep"):
                task = {"say": lambda: robot.say(args.text),
                        "navigate": lambda: robot.navigate(args.destination),
                        "course": lambda: robot.run_course(args.name),
                        "sweep": lambda: robot.sweep(args.rooms, keep_order=args.keep_order)}[args.cmd]()
                if args.wait:
                    task = robot.wait(task)
                show(task)
                if args.capture:
                    frame = robot.capture()
                    open(args.capture, "wb").write(frame.jpeg)
                    print(f"saved {args.capture} ({len(frame.jpeg) // 1024} KiB) pose={frame.pose}")
            elif args.cmd == "status":
                show(robot.status())
            elif args.cmd == "health":
                show(robot.health())
            elif args.cmd == "stop":
                show(robot.stop())
            elif args.cmd == "capture":
                frame = robot.capture(max_width=args.max_width)
                open(args.file, "wb").write(frame.jpeg)
                print(f"saved {args.file} ({len(frame.jpeg) // 1024} KiB) pose={frame.pose} age={frame.age_s:.2f}s")
            elif args.cmd == "reset":
                result = robot.reset(reload_scene=args.reload_scene, restart_launch=not args.keep_launch)
                show(result)
                return 0 if result["ok"] else 1
    except RobotClientError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

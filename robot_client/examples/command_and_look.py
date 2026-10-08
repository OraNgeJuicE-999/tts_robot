"""Example: the loop a speech/VLM pipeline would run.

    python examples/command_and_look.py --url http://140.96.28.176:8000 --token SECRET \
        "go to the loading bay"
"""

import argparse

from robot_client import RobotClient


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--url", required=True)
    p.add_argument("--token", default="")
    p.add_argument("--no-reset", action="store_true")
    p.add_argument("instruction")
    args = p.parse_args()

    with RobotClient(args.url, token=args.token) as robot:
        if not args.no_reset:
            result = robot.reset()                       # clean start for this episode
            print("reset ok" if result["ok"] else f"reset problems: {result['steps']}")

        task = robot.say(args.instruction)               # your transcript goes in here
        task = robot.wait(task)
        print("task:", task["state"], task["detail"], "| interpreted as:", task["interpreted_command"])

        if task["state"] == "arrived":
            frame = robot.capture(max_width=640)         # hand this to your VLM
            with open("arrived.jpg", "wb") as f:
                f.write(frame.jpeg)
            print("saved arrived.jpg taken at", frame.pose)


if __name__ == "__main__":
    main()

"""Headless test of factory_dog.usda: play it and print the dog's body pose once a second.

    ROS_DOMAIN_ID=77 ~/isaac_sim/bin/python3.12 test_dog_walk.py [seconds]

Drive it from another shell meanwhile (same ROS_DOMAIN_ID), e.g.
    ros2 topic pub -r 20 /ackermann_cmd ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 1.0}}"
"""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 120
SCENE = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "factory_dog.usda")

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import carb  # noqa: E402
import omni.kit.app  # noqa: E402

carb.settings.get_settings().set("/app/omni.graph.scriptnode/opt_in", True)
ext = omni.kit.app.get_app().get_extension_manager()
for name in ("isaacsim.ros2.bridge", "isaacsim.sensors.physx", "omni.graph.scriptnode"):
    ext.set_extension_enabled_immediate(name, True)

import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.utils.stage import is_stage_loading  # noqa: E402
from pxr import UsdGeom  # noqa: E402

for _ in range(60):          # let the freshly enabled extensions settle before loading (headless load race)
    app.update()
omni.usd.get_context().open_stage(SCENE)
while is_stage_loading():
    app.update()
for _ in range(30):
    app.update()
stage = omni.usd.get_context().get_stage()
body = stage.GetPrimAtPath("/Spot/body")
print("TEST stage open, body valid:", body.IsValid(), file=sys.stderr, flush=True)
RATE = float(stage.GetPrimAtPath("/PhysicsScene").GetAttribute("physxScene:timeStepsPerSecond").Get() or 60)
print("TEST physics rate", RATE, file=sys.stderr, flush=True)

import omni.physx  # noqa: E402

steps = [0]
_count_sub = omni.physx.get_physx_interface().subscribe_physics_step_events(lambda dt: steps.__setitem__(0, steps[0] + 1))
tl = omni.timeline.get_timeline_interface()
tl.play()
frames, last_steps, last_wall = 0, 0, time.time()
t0 = time.time()
next_print = 0.0
while time.time() - t0 < SECONDS:
    app.update()
    frames += 1
    el = time.time() - t0
    if el >= next_print:
        next_print += 1.0
        m = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(0)
        p = m.ExtractTranslation()
        now = time.time()
        rtf = (steps[0] - last_steps) / RATE / max(now - last_wall, 1e-6)
        print(f"TEST wall={el:5.1f}s fps={frames / max(now - last_wall, 1e-6):5.1f} physics_steps={steps[0]} rtf={rtf:4.2f} "
              f"body=({p[0]:6.2f}, {p[1]:6.2f}, {p[2]:5.2f})", file=sys.stderr, flush=True)
        frames, last_steps, last_wall = 0, steps[0], now
tl.stop()
app.update()
print("TEST done", file=sys.stderr, flush=True)
os._exit(0)

"""Spot walking controller for factory_dog.usda (loaded by the /Spot_ROS/Drive ScriptNode).

The navigation stack drives the leatherback with AckermannDriveStamped on
/ackermann_cmd (speed + steering angle). The dog listens on the same topic
(ROS2SubscribeAckermannDrive node in the graph) and turns it into the walking
policy's command:   vx = speed,  wz = speed * tan(steering) / WHEELBASE
-- i.e. the dog follows exactly the arc the car would have driven, so DWA and
the planner work unchanged.

Every 20 ms (50 Hz) Isaac's trained flat-terrain policy (SpotFlatTerrainPolicy,
see make_spot_policy) turns that command into joint targets. Physics runs at
200 Hz in factory_dog.usda (the policy was trained at 500 Hz; 200 Hz tested
fine and runs faster). If no command arrives for STALE_S seconds the dog
stands still.

Edit this file, then press Stop/Play in Isaac -- the ScriptNode re-reads it.
"""

import builtins
import importlib.util
import math
import os
import sys

import carb
import omni.graph.core as og
import omni.kit.app
import omni.physx
import omni.timeline

SPOT_PATH = "/Spot"
SUB_NODE = "/Spot_ROS/Drive/ros2_subscribe_ackermann"
COUNTER_NODE = "/Spot_ROS/Drive/message_counter"

WHEELBASE = 0.32        # leatherback wheelBase (ackermann_controller) -- same arcs as the car
MAX_VX = (-1.0, 2.0)    # m/s   (policy was trained on -2..3; stay inside it)
MAX_WZ = 1.5            # rad/s (trained on +-2)
STALE_S = 0.5           # no new /ackermann_cmd for this long -> stand still
POLICY_PERIOD = 0.02    # s -- the policy was trained to act at 50 Hz

ASSETS = "https://omniverse-content-staging.s3-us-west-2.amazonaws.com/Assets/Isaac/6.0/Isaac"
POLICY = ASSETS + "/Samples/Policies/Spot_Policies/spot_policy.pt"
POLICY_ENV = ASSETS + "/Samples/Policies/Spot_Policies/spot_env.yaml"


def _policy_controller_class():
    """PolicyController from Isaac's isaacsim.robot.policy.examples, loaded straight from
    its folder. Enabling that extension pulls in its example-browser UI, which crashes a
    headless app -- the controller code itself needs none of it."""
    name = "_factory_policy_controllers"
    if name not in sys.modules:
        import isaacsim
        ext_mgr = omni.kit.app.get_app().get_extension_manager()
        for dep in ("isaacsim.core.experimental.prims", "isaacsim.core.experimental.utils"):
            ext_mgr.set_extension_enabled_immediate(dep, True)
        pkg = os.path.join(os.path.dirname(isaacsim.__file__), "exts", "isaacsim.robot.policy.examples",
                           "isaacsim", "robot", "policy", "examples", "controllers")
        spec = importlib.util.spec_from_file_location(name, os.path.join(pkg, "__init__.py"),
                                                      submodule_search_locations=[pkg])
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
    return sys.modules[name].PolicyController


def make_spot_policy(prim_path):
    """Isaac's SpotFlatTerrainPolicy (robots/spot.py, Apache-2.0), minus the extension import."""
    import warp as wp
    import isaacsim.core.experimental.utils.transform as transform_utils
    from isaacsim.core.deprecation_manager import import_module
    torch = import_module("torch")

    class SpotPolicy(_policy_controller_class()):
        def __init__(self):
            super().__init__(prim_path)
            self.load_policy(POLICY, POLICY_ENV)
            self._action_scale = 0.2
            self._previous_action = torch.zeros(12)
            self._policy_counter = 0
            self.torch = torch

        def _compute_observation(self, command):
            lin_vel_I, ang_vel_I = self.robot.get_velocities()
            _, q_IB = self.robot.get_world_poses()
            R_BI = wp.to_torch(transform_utils.quaternion_to_rotation_matrix(q_IB)).squeeze().t()
            dev = torch.device(str(self.robot._device))
            obs = torch.zeros(48, device=dev)
            obs[:3] = (R_BI @ wp.to_torch(lin_vel_I).t()).squeeze()
            obs[3:6] = (R_BI @ wp.to_torch(ang_vel_I).t()).squeeze()
            obs[6:9] = (R_BI @ torch.tensor([0.0, 0.0, -1.0], device=dev)).squeeze()
            obs[9:12] = command
            obs[12:24] = wp.to_torch(self.robot.get_dof_positions()) - self.default_pos
            obs[24:36] = wp.to_torch(self.robot.get_dof_velocities()) - self.default_vel
            obs[36:48] = self._previous_action
            return obs

        def forward(self, dt, command):
            # the policy runs at 50 Hz (every `decimation` physics steps); joint targets stay
            # set in PhysX in between, so only write them when they change (saves ~90% of
            # the Python work per physics step compared to Isaac's example)
            if self._policy_counter % self._decimation == 0:
                self.action = self._compute_action(self._compute_observation(command))
                self._previous_action = self.action.clone()
                self.robot.set_dof_position_targets(
                    positions=wp.from_torch(self.default_pos + self.action * self._action_scale))
            self._policy_counter += 1

    return SpotPolicy()


class SpotWalker:
    def __init__(self):
        self.policy = None
        self.ready = False
        self.command = [0.0, 0.0, 0.0]
        self.last_count = None
        self.last_msg_time = -1e9
        self.sim_time = 0.0
        self.physx_sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_physics_step)
        tl = omni.timeline.get_timeline_interface()
        self.timeline_sub = tl.get_timeline_event_stream().create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP), self._on_stop)
        carb.log_info("[spot_walker] ready")

    # -- called from the ScriptNode every frame -----------------------------
    def tick(self):
        """Read the latest /ackermann_cmd from the graph and update the command."""
        now = self.sim_time       # physics time since play (the timeline clock can loop)
        try:
            count = og.Controller.attribute(COUNTER_NODE + ".outputs:count").get()
            speed = float(og.Controller.attribute(SUB_NODE + ".outputs:speed").get())
            steer = float(og.Controller.attribute(SUB_NODE + ".outputs:steeringAngle").get())
        except Exception as exc:  # graph not evaluated yet
            carb.log_warn(f"[spot_walker] cannot read command: {exc}")
            return
        if count != self.last_count:
            self.last_count = count
            self.last_msg_time = now
        if now - self.last_msg_time > STALE_S:
            self.command = [0.0, 0.0, 0.0]
            return
        vx = min(max(speed, MAX_VX[0]), MAX_VX[1])
        wz = vx * math.tan(steer) / WHEELBASE
        self.command = [vx, 0.0, min(max(wz, -MAX_WZ), MAX_WZ)]

    # -- physics ------------------------------------------------------------
    def _on_physics_step(self, dt):
        if not omni.timeline.get_timeline_interface().is_playing():
            return
        self.sim_time += dt
        try:
            if self.policy is None:
                self.policy = make_spot_policy(SPOT_PATH)
                self.ready = False
            if not self.policy.robot.is_physics_tensor_entity_valid():
                self.ready = False
                return
            if not self.ready:
                self.policy.initialize()
                self.policy.post_reset()
                # the policy acts at 50 Hz: every 10 steps at the trained 500 Hz physics,
                # every 4 at 200 Hz, ...
                self.policy._decimation = max(1, round(POLICY_PERIOD / dt))
                self.ready = True
                carb.log_warn(f"[spot_walker] policy initialised: physics {1 / dt:.0f} Hz, "
                              f"policy every {self.policy._decimation} steps")
                return
            cmd = self.policy.torch.tensor(self.command, device=self.policy.default_pos.device)
            self.policy.forward(dt, cmd)
        except Exception as exc:
            carb.log_error(f"[spot_walker] physics step failed: {exc}")
            self.policy, self.ready = None, False

    def _on_stop(self, _event):
        # the articulation view dies with the simulation; rebuild on next play
        self.policy, self.ready = None, False
        self.last_count, self.last_msg_time = None, -1e9
        self.command = [0.0, 0.0, 0.0]
        self.sim_time = 0.0

    def shutdown(self):
        self.physx_sub = None
        self.timeline_sub = None
        self.policy = None


def get_walker():
    """One walker per Kit process: re-running the ScriptNode setup replaces the old one."""
    old = getattr(builtins, "_factory_spot_walker", None)
    if old is not None:
        old.shutdown()
    builtins._factory_spot_walker = SpotWalker()
    return builtins._factory_spot_walker

"""ROS2 node that bridges named-location commands into nav goals."""

import json
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped
from tf_transformations import quaternion_from_euler
from ament_index_python import get_package_share_directory

from jetracer_navigation.locations import load_location_map, get_location, LocationNotFoundError


class GoalBridge(Node):
    def __init__(self):
        super().__init__('goal_bridge')

        location_path = os.path.join(get_package_share_directory('jetracer_navigation'), 'config', 'locations_factory.json')
        self.declare_parameter('location_file', location_path)
        self.location_file = self.get_parameter('location_file').value

        self.location_map = load_location_map(self.location_file)
        # A locations file may also define its own courses ({"courses": {name: [stops]}}),
        # next to the locations they use -- e.g. config/locations_factory.json.
        file_courses = self.location_map.pop("courses", {})

        # Named patrol routes, keyed by the command_name that triggers them.
        # Order matters within each list -- walked start to finish, one
        # waypoint per /goal_reached signal.
        self.courses = {
            "full_survey": [
                "TOP_LEFT", "BOTTOM_LEFT",
                "HALLWAY1_BOT", "HALLWAY1_TOP",
                "HALLWAY2_TOP", "HALLWAY2_BOT",
                "HALLWAY3_BOT", "HALLWAY3_TOP",
                "TOP_RIGHT", "BOTTOM_LEFT",
            ],
            "survey": [
                "TOP_LEFT", "BOTTOM_LEFT",
                "BOTTOM_RIGHT", "TOP_RIGHT",
                "START",
            ],
        }
        self.courses.update(file_courses)
        for cname, stops in file_courses.items():
            unknown = [s for s in stops if s not in self.location_map]
            if unknown:
                self.get_logger().warning(f"course {cname!r} has unknown stops: {unknown}")
        self.get_logger().info(f"{len(self.location_map)} locations from {self.location_file}; "
                               f"courses: {sorted(self.courses)}")
        self.course = None        # the active route's waypoint list
        self.course_index = None  # None = not currently running a course
        self.course_started = False

        self.command_sub = self.create_subscription(String, '/robot_command', self.command_callback, 10)
        self.goal_reached_sub = self.create_subscription(Bool, '/goal_reached', self.goal_reached_callback, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

    def command_callback(self, msg):
        try:
            command = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warning(f"Command JSON Error: {exc}")
            return

        command_name = command.get("command_name")
        self.get_logger().info(f"command_callback: received command_name={command_name!r}")

        if command_name == "navigate":
            loc = command.get("parameters", {}).get("destination")
            if loc is None:
                self.get_logger().warning(f"navigate command missing destination: {command}")
                return
            # a single goal replaces any course in progress (otherwise the
            # course would resume at the next /goal_reached)
            self.course_started, self.course_index = False, None
            self.publish_goal_for_location(loc)
            return

        elif command_name == "sweep":
            # {"command_name": "sweep", "parameters": {"rooms": ["production", "storage"]}}
            # rooms: list or string ("production and storage", "all"); keep_order: visit as given
            params = command.get("parameters", {})
            stops, problem = self.build_sweep(params.get("rooms"), bool(params.get("keep_order", False)))
            if problem:
                self.get_logger().warning(f"sweep: {problem}")
                return
            self.courses["_requested_sweep"] = stops
            self.start_course("_requested_sweep")
            return

        elif command_name in self.courses:
            # TODO: once validate_course() below is implemented, decide
            # whether starting a course should gate on its result before
            # calling start_course() at all.
            self.start_course(command_name)
            return

    def build_sweep(self, rooms, keep_order=False):
        """Join the per-room sweep courses ("sweep_<room>" in the locations
        file) of the requested rooms into one course. Returns (stops, problem)."""
        sweeps = {name[len("sweep_"):].upper(): stops
                  for name, stops in self.courses.items() if name.startswith("sweep_")}
        if not sweeps:
            return None, "no sweep_<room> courses in the locations file"
        if rooms is None:
            return None, f"no rooms given; choose from {sorted(sweeps)} or 'all'"
        if isinstance(rooms, str):
            rooms = [r for part in rooms.replace(" and ", ",").split(",") for r in [part] if r.strip()]

        def norm(r):
            r = str(r).strip().upper().replace("-", "_").replace(" ", "_")
            for prefix in ("SWEEP_", "THE_"):
                r = r[len(prefix):] if r.startswith(prefix) else r
            return r[:-5] if r.endswith("_ROOM") and r[:-5] in sweeps else r

        wanted = [norm(r) for r in rooms]
        if "ALL" in wanted:
            if "full_survey" in self.courses:     # every room swept, then back to START
                self.get_logger().info("sweep: all -> full_survey")
                return list(self.courses["full_survey"]), None
            wanted = list(sweeps)                 # survey order (the file's order)
        unknown = [r for r in wanted if r not in sweeps]
        if unknown:
            return None, f"unknown room(s) {unknown}; choose from {sorted(sweeps)} or 'all'"
        wanted = list(dict.fromkeys(wanted))      # drop repeats, keep first occurrence
        if not keep_order:
            order = list(sweeps)
            wanted.sort(key=order.index)          # efficient order = the full-survey order
        stops = [s for r in wanted for s in sweeps[r]]
        self.get_logger().info(f"sweep: {wanted} -> {len(stops)} stops")
        return stops, None

    def validate_course(self) -> bool:
        """TODO (course dry-run validation): before committing to driving
        the whole survey route, check that every consecutive waypoint pair
        in self.course actually has a feasible A* path -- so an infeasible
        leg (e.g. one blocked by a_star_planner's inflation_radius) is
        caught before the robot ever leaves the first waypoint, instead of
        discovered mid-course when it's stuck partway through with nowhere
        to go. Worth working out:
          - Where should this run: once at node startup (as soon as a map
            is available), or every time "survey" is triggered?
          - goal_bridge doesn't currently subscribe to /map at all, and has
            no A* planning logic of its own. a_star.py's AStarImplementation
            is kept separate from a_star_planner.py specifically so it's
            reusable/testable standalone (see that module's own docstring)
            -- does that mean goal_bridge should import it directly and
            keep its own copy of the map, or should this ask a_star_planner
            to do the check instead (and if so, how -- a service call?),
            so the planning logic and its inflation_radius aren't
            duplicated in two places that could drift out of sync?
          - If a leg turns out infeasible, what should happen: refuse to
            start the whole course, skip just that leg, or log a warning
            and let it fail the way it does today (silently, discovered
            only when the robot gets there)?
        """
        pass

    def start_course(self, name=None):
        """Begin walking self.courses[name] from the first waypoint, and
        (since goal_reached_callback calls back into this same method with
        name=None) advance to the next one on every later call, stopping
        once the last waypoint has been reached rather than published."""
        if name is not None:
            self.course = self.courses[name]
            self.course_index = None  # (re)start this route from the top, even mid-course

        if self.course_index is None:
            self.course_index = 0
            self.course_started = True
        elif self.course_index >= len(self.course) - 1:
            self.course_started = False
            self.course_index = None
            return
        else:
            self.course_index += 1

        self.publish_goal_for_location(self.course[self.course_index])



    def goal_reached_callback(self, msg):
        """Advance to the next course waypoint when dwa_controller signals
        /goal_reached, if a course is currently running."""
        
        if self.course_started:
            self.start_course()
        return

    def publish_goal_for_location(self, name):
        """Look up name via locations.py and publish it as a /goal_pose."""
        try:
            x, y, yaw = get_location(self.location_map, name)
        except LocationNotFoundError as e:
            self.get_logger().warning(f'Location Library Error: {e}')
            return

        pub = PoseStamped()
        pub.header.frame_id = 'map'
        pub.header.stamp = self.get_clock().now().to_msg()
        pub.pose.position.x = x
        pub.pose.position.y = y
        pub.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_euler(0, 0, yaw)
        pub.pose.orientation.x = qx
        pub.pose.orientation.y = qy
        pub.pose.orientation.z = qz
        pub.pose.orientation.w = qw

        self.goal_pub.publish(pub)
        self.get_logger().info(f"publish_goal_for_location: {name} -> ({x:.2f}, {y:.2f}, yaw={yaw:.2f})")


def main(args=None):
    rclpy.init(args=args)
    node = GoalBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
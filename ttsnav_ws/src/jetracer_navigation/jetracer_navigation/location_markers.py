"""Shows the named locations and courses from a locations file in RViz.

Publishes a MarkerArray on /location_markers (latched): a labelled pin for
every named place, a small dot for every sweep point (names containing
"_SW"), and a line through the stops of each shown course (numbered).
leatherback.rviz already has a "Locations" display for it.

Parameter `courses`: comma-separated names/patterns of the courses to draw
(default "quick_survey,sweep_*"; full_survey is the sweeps chained, so it
would only draw over them).

    ros2 run jetracer_navigation location_markers --ros-args -p location_file:=/path/locations_factory.json
"""

import fnmatch
import os

import rclpy
from ament_index_python import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from jetracer_navigation.locations import load_location_map

COURSE_COLORS = [(0.15, 0.45, 1.0), (1.0, 0.55, 0.0), (0.2, 0.8, 0.3)]


class LocationMarkers(Node):
    def __init__(self):
        super().__init__("location_markers")
        default = os.path.join(get_package_share_directory("jetracer_navigation"), "config", "locations_factory.json")
        self.declare_parameter("location_file", default)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("courses", "quick_survey,sweep_*")
        patterns = [p.strip() for p in self.get_parameter("courses").value.split(",") if p.strip()]
        path = self.get_parameter("location_file").value
        frame = self.get_parameter("frame_id").value

        data = load_location_map(path)
        courses = data.pop("courses", {})
        markers = MarkerArray()

        def marker(ns, mid, mtype):
            m = Marker()
            m.header.frame_id = frame
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        for i, (name, loc) in enumerate(sorted(data.items())):
            if "_SW" in name:                       # sweep point: small dot, no label
                dot = marker("sweep_points", i, Marker.SPHERE)
                dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = loc["x"], loc["y"], 0.2
                dot.scale.x = dot.scale.y = dot.scale.z = 0.35
                dot.color.r, dot.color.g, dot.color.b, dot.color.a = 0.15, 0.65, 0.35, 0.9
                markers.markers.append(dot)
                continue
            pin = marker("pins", i, Marker.CYLINDER)
            pin.pose.position.x, pin.pose.position.y, pin.pose.position.z = loc["x"], loc["y"], 0.4
            pin.scale.x = pin.scale.y = 0.5
            pin.scale.z = 0.8
            pin.color.r, pin.color.g, pin.color.b, pin.color.a = 0.9, 0.15, 0.15, 0.9
            label = marker("labels", i, Marker.TEXT_VIEW_FACING)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = loc["x"], loc["y"], 1.4
            label.scale.z = 0.9
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = name
            markers.markers += [pin, label]

        shown = {n: s for n, s in courses.items() if any(fnmatch.fnmatch(n, p) for p in patterns)}
        for c, (cname, stops) in enumerate(shown.items()):
            line = marker(f"course/{cname}", 0, Marker.LINE_STRIP)
            line.scale.x = 0.12
            r, g, b = (0.15, 0.65, 0.35) if cname.startswith("sweep_") else COURSE_COLORS[c % len(COURSE_COLORS)]
            line.color.r, line.color.g, line.color.b, line.color.a = r, g, b, 0.9
            sweep = cname.startswith("sweep_")
            for k, stop in enumerate(stops):
                if stop not in data:
                    self.get_logger().warning(f"course {cname!r}: unknown stop {stop!r}")
                    continue
                line.points.append(Point(x=float(data[stop]["x"]), y=float(data[stop]["y"]), z=0.05))
                if sweep and k in (0, len(stops) - 1):
                    continue                        # the room pin already has its label
                num = marker(f"course/{cname}/order", k, Marker.TEXT_VIEW_FACING)
                num.pose.position.x, num.pose.position.y, num.pose.position.z = data[stop]["x"], data[stop]["y"], 2.3
                num.scale.z = 0.7
                num.color.r, num.color.g, num.color.b, num.color.a = r, g, b, 1.0
                num.text = str(k) if sweep else f"{cname} #{k + 1}"
                markers.markers.append(num)
            markers.markers.append(line)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)   # RViz gets it whenever it starts
        self.pub = self.create_publisher(MarkerArray, "/location_markers", qos)
        self.pub.publish(markers)
        self.get_logger().info(f"{len(data)} locations, showing {len(shown)} of {len(courses)} course(s) from {path}")


def main(args=None):
    rclpy.init(args=args)
    node = LocationMarkers()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

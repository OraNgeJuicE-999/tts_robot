#!/usr/bin/env python3
"""Drive the leatherback on a fixed tour of factory.usda for SLAM mapping.

Pure-pursuit on /odom along a hand-planned route through all eight rooms
(A-B-C-J-I-L-I-B-F-E-F-G-H-D-K-D-C-B-A: every room, with loop closures through B, C, D, F and I),
publishing AckermannDriveStamped on /ackermann_cmd. The waypoints are in
world coordinates and follow the clear lanes of build_factory_usda.py's
layout; they must be updated if that layout changes.

Isaac's odometry starts at (0, 0, yaw 0) wherever the car spawns, so the
first /odom message is taken as the spawn pose ROBOT_START / START_YAW and
everything after is mapped into world coordinates from there.

    ros2 launch jetracer_navigation mapping_launch.py      # in another shell
    python3 factory_mapping_drive.py                        # sim must be playing
"""

import math
import sys

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

ROBOT_START = (0.0, 3.0)
START_YAW = math.pi / 2  # leatherback_ROS_01 is spawned facing +Y

WHEELBASE = 0.32
MAX_STEER = 0.322
CRUISE = 0.5       # m/s
SLOW = 0.3         # m/s through tight turns
LOOKAHEAD = 0.9    # m
GOAL_TOL = 0.4     # m
STUCK_S = 15.0     # stop if no progress for this long (sim seconds)

# (x, y, label) -- label is printed when the waypoint is reached
ROUTE = [
    # A -> B
    (0.0, 5.5, ""), (8.2, 5.5, ""), (8.2, 9.3, ""), (0.1, 9.4, ""), (-2.3, 10.2, ""), (-2.3, 14.6, ""),
    (-6.0, 14.7, ""), (-6.0, 18.0, "leaving A"), (-6.0, 22.0, ""),
    # B -> C
    (-6.0, 26.0, "in B"), (-6.0, 37.1, ""), (6.0, 37.1, ""), (6.0, 43.0, "leaving B"),
    # C -> J (machine shop)
    (6.0, 50.5, "in C"), (3.0, 56.0, ""), (-8.0, 56.0, ""), (-14.0, 56.0, "C->J cross hallway"),
    (-19.0, 56.0, "in J"), (-21.7, 56.0, ""), (-21.7, 67.5, ""), (-45.6, 67.5, ""), (-45.6, 43.0, ""),
    (-46.0, 40.5, ""), (-46.0, 36.0, "J->I hallway"),
    # I (production) -> L (heavy stores) -> back to I
    (-46.0, 30.0, "in I"), (-46.0, 28.5, ""), (-25.5, 28.5, ""), (-25.5, 2.5, ""), (-30.0, 1.2, ""),
    (-30.0, -4.0, "I->L hallway"),
    (-30.0, -11.0, "in L"), (-30.0, -22.0, ""), (-21.5, -22.0, ""), (-21.5, -11.0, ""), (-28.5, -10.4, ""),
    (-30.0, -8.5, ""), (-30.0, -4.0, "leaving L"),
    (-30.0, 1.5, "back in I"), (-30.0, 2.5, ""), (-55.5, 2.5, ""), (-55.5, 28.5, ""), (-22.0, 28.3, ""),
    (-18.5, 28.0, ""), (-14.0, 28.0, "I->B cross hallway"),
    # B -> F
    (-8.0, 28.0, "back in B"), (-6.5, 30.3, ""), (7.0, 30.3, ""), (8.0, 32.0, ""), (12.0, 32.0, "B->F cross hallway"),
    # F -> E -> F
    (19.5, 32.0, "in F"), (22.5, 31.5, ""), (22.0, 27.0, ""), (22.0, 22.0, "F->E hallway"),
    (22.0, 14.3, "in E"), (36.2, 14.3, ""), (36.2, 7.3, ""), (36.2, 2.2, ""), (19.6, 2.2, ""),
    (19.6, 8.0, ""), (20.5, 12.0, ""), (22.0, 17.0, "leaving E"), (22.0, 22.0, ""),
    (22.0, 27.0, "back in F"), (22.5, 31.5, ""), (28.8, 31.5, ""), (33.3, 31.5, ""), (33.3, 37.5, ""),
    (34.0, 41.0, "F->G hallway"),
    # G -> H -> D
    (34.0, 51.0, "in G"), (35.0, 55.0, ""), (33.0, 59.0, ""), (28.0, 61.0, ""), (28.0, 66.0, "G->H hallway"),
    (28.0, 74.0, "in H"), (30.0, 79.0, ""), (33.0, 80.5, ""), (32.5, 85.5, ""), (24.0, 85.5, ""),
    (24.0, 80.0, ""), (12.0, 80.0, "H->D cross hallway"),
    # D -> K (shipping) -> back to D
    (8.5, 80.0, "in D"), (4.0, 80.5, ""), (-6.0, 84.0, ""), (-12.0, 84.0, "D->K cross hallway"),
    (-21.0, 84.0, "in K"), (-39.0, 84.0, ""), (-39.0, 92.5, ""), (-21.0, 92.5, ""), (-21.0, 86.0, ""),
    (-18.5, 84.3, ""), (-14.0, 84.0, "leaving K"),
    # D -> C -> B -> A
    (-8.0, 84.0, "back in D"), (-4.0, 80.0, ""), (0.0, 76.0, ""), (0.0, 70.0, "D->C hallway"),
    (0.0, 62.0, "back in C"), (3.0, 56.0, ""), (6.0, 51.0, ""), (6.0, 45.0, "C->B hallway"),
    (6.0, 37.1, "back in B"), (-6.0, 37.1, ""), (-6.0, 26.0, ""), (-6.0, 20.0, "B->A hallway"),
    (-6.0, 14.7, "back in A"), (-2.3, 14.6, ""), (-2.3, 10.2, ""), (0.1, 9.4, ""), (0.0, 4.0, "tour complete"),
]


class TourDriver(Node):
    def __init__(self):
        super().__init__("factory_mapping_drive")
        self.pub = self.create_publisher(AckermannDriveStamped, "/ackermann_cmd", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.path = [ROBOT_START] + [(x, y) for x, y, _ in ROUTE]
        self.labels = [""] + [lbl for _, _, lbl in ROUTE]
        self.seg = 0            # current segment index: path[seg] -> path[seg+1]
        self.origin = None      # (x0, y0, yaw0) of the first odom message
        self.pose = None
        self.last_progress = (None, 0.0)  # (sim time, best progress so far)
        self.done = False
        self.create_timer(0.05, self.step)

    def on_odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.origin is None:
            self.origin = (p.position.x, p.position.y, yaw)
        x0, y0, yaw0 = self.origin
        d = START_YAW - yaw0
        dx, dy = p.position.x - x0, p.position.y - y0
        wx = ROBOT_START[0] + math.cos(d) * dx - math.sin(d) * dy
        wy = ROBOT_START[1] + math.sin(d) * dx + math.cos(d) * dy
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose = (wx, wy, yaw + d, t)

    def send(self, speed, steer):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drive.speed = float(speed)
        m.drive.steering_angle = float(steer)
        self.pub.publish(m)

    def lookahead_point(self, x, y):
        """Advance the active segment past the car, then walk LOOKAHEAD metres along the path."""
        while self.seg < len(self.path) - 2:
            ax, ay = self.path[self.seg]
            bx, by = self.path[self.seg + 1]
            vx, vy = bx - ax, by - ay
            L2 = vx * vx + vy * vy
            u = ((x - ax) * vx + (y - ay) * vy) / L2 if L2 else 1.0
            if u < 1.0 and math.hypot(bx - x, by - y) > GOAL_TOL:
                break
            self.seg += 1
            if self.labels[self.seg]:
                self.get_logger().info(f"reached wp {self.seg}/{len(self.path) - 1}: {self.labels[self.seg]}")
                print(f"WAYPOINT {self.seg}/{len(self.path) - 1} {self.labels[self.seg]}", flush=True)
        # project onto current segment, then walk forward LOOKAHEAD
        ax, ay = self.path[self.seg]
        bx, by = self.path[self.seg + 1]
        vx, vy = bx - ax, by - ay
        L = math.hypot(vx, vy) or 1e-6
        u = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / (L * L)))
        rem = LOOKAHEAD + 0.0
        px, py, i = ax + u * vx, ay + u * vy, self.seg
        while True:
            nx, ny = self.path[i + 1]
            d = math.hypot(nx - px, ny - py)
            if d >= rem or i + 1 == len(self.path) - 1:
                f = min(1.0, rem / d) if d > 1e-6 else 1.0
                return px + f * (nx - px), py + f * (ny - py)
            rem -= d
            px, py, i = nx, ny, i + 1

    def step(self):
        if self.done or self.pose is None:
            return
        x, y, yaw, t = self.pose
        gx, gy = self.path[-1]
        if self.seg >= len(self.path) - 2 and math.hypot(gx - x, gy - y) < GOAL_TOL:
            self.send(0.0, 0.0)
            print("WAYPOINT DONE tour complete", flush=True)
            self.done = True
            return
        tx, ty = self.lookahead_point(x, y)
        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        ld = max(0.3, math.hypot(tx - x, ty - y))
        steer = math.atan2(2.0 * WHEELBASE * math.sin(alpha), ld)
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        speed = SLOW if abs(steer) > 0.6 * MAX_STEER or abs(alpha) > 0.8 else CRUISE
        self.send(speed, steer)

        # stuck watchdog: progress = segments completed, minus the fraction
        # of the current segment still to go; must keep increasing
        nx, ny = self.path[self.seg + 1]
        progress = self.seg - math.hypot(nx - x, ny - y) / 100.0
        t0, best = self.last_progress
        if t0 is None or progress > best + 0.002:
            self.last_progress = (t, progress)
        elif t - t0 > STUCK_S:
            self.send(0.0, 0.0)
            print(f"STUCK at ({x:.2f}, {y:.2f}) heading to wp {self.seg + 1} "
                  f"{self.path[self.seg + 1]} -- stopping", flush=True)
            self.done = True


def main():
    rclpy.init()
    node = TourDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.send(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

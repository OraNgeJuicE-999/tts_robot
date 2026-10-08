import asyncio
import json
import time
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

from jetracer_navigation.dog_bridge_client import DogBridgeClient, DogBridgeError


@dataclass
class ActiveCommand:
    command_id: str
    message_id: str
    destination: str


class DogBridgeAdapter(Node):
    def __init__(self):
        super().__init__('dog_bridge_adapter')

        self.declare_parameter('bridge_url', 'http://127.0.0.1:8090')
        self.declare_parameter('image_topic', '/rgb')
        self.declare_parameter('poll_interval_sec', 1.0)
        self.declare_parameter('image_forward_interval_sec', 4.0)

        self.client = DogBridgeClient(self.get_parameter('bridge_url').value)
        self.cv_bridge = CvBridge()

        self.active: ActiveCommand | None = None
        self.last_forward_time = None

        self.command_pub = self.create_publisher(String, '/robot_command', 10)
        self.goal_reached_sub = self.create_subscription(
            Bool, '/goal_reached', self.goal_reached_callback, 10)
        self.image_sub = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.image_callback, 10)

        self.create_timer(self.get_parameter('poll_interval_sec').value, self.poll_bridge)

    def poll_bridge(self):
        if self.active is not None:
            return

        try:
            message = asyncio.run(self.client.get_next_command())
        except DogBridgeError as exc:
            self.get_logger().warning(f"poll_bridge: bridge unreachable: {exc}")
            return

        if message is None:
            return

        message_type = message.get("type")
        if message_type == "navigation_target":
            self._handle_target(message)
        elif message_type == "navigation_stop":
            self._handle_stop(message)
        else:
            self.get_logger().warning(f"poll_bridge: unknown message type: {message_type!r}")

        try:
            asyncio.run(self.client.ack(message["message_id"]))
        except DogBridgeError as exc:
            self.get_logger().warning(f"poll_bridge: ack failed: {exc}")

    def _handle_target(self, message):
        command_id = message["command_id"]
        destination = message["destination"]

        payload = {
            "command_name": "navigate",
            "command_id": command_id,
            "parameters": {"destination": destination},
        }
        out = String()
        out.data = json.dumps(payload)
        self.command_pub.publish(out)

        self.active = ActiveCommand(
            command_id=command_id, message_id=message["message_id"], destination=destination)
        self.get_logger().info(f"published navigate -> {destination} (command_id={command_id})")

    def _handle_stop(self, message):
        active = self.active
        self.active = None
        if active is None:
            self.get_logger().warning("received a stop with nothing active; nothing to report")
            return
        reason = message.get("reason", "stopped")
        try:
            asyncio.run(self.client.post_report(active.command_id, "cancelled", reason))
        except DogBridgeError as exc:
            self.get_logger().warning(f"_handle_stop: post_report failed: {exc}")

    def goal_reached_callback(self, msg):
        if not msg.data:
            return
        active = self.active
        if active is None:
            self.get_logger().warning("goal_reached with no active command; ignoring")
            return
        self.active = None
        try:
            asyncio.run(self.client.post_report(active.command_id, "arrived"))
        except DogBridgeError as exc:
            self.get_logger().warning(f"goal_reached_callback: post_report failed: {exc}")

    def image_callback(self, msg):
        active = self.active
        if active is None:
            return

        now = time.monotonic()
        interval = self.get_parameter('image_forward_interval_sec').value
        if self.last_forward_time is not None and now - self.last_forward_time < interval:
            return
        self.last_forward_time = now

        cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        ok, buf = cv2.imencode('.jpg', cv_image)
        if not ok:
            self.get_logger().warning("image_callback: JPEG encode failed")
            return

        try:
            asyncio.run(self.client.post_image(active.command_id, buf.tobytes()))
        except DogBridgeError as exc:
            self.get_logger().warning(f"image_callback: post_image failed: {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = DogBridgeAdapter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

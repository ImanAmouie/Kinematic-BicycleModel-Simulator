"""Demo publisher: drives a pose around a circle to test the viewer.

This is NOT a vehicle model. It only evaluates a circle as a function of time,
so the viewer can be checked before students write their own model.
"""

import math

import rclpy
from rclpy.node import Node

from viz_interfaces.msg import VehiclePose


class DemoPublisher(Node):
    """Publish a pose that moves counter-clockwise on a circle."""

    def __init__(self):
        """Declare parameters and start the publishing timer."""
        super().__init__("demo_publisher")
        self.declare_parameter("radius", 3.0)
        self.declare_parameter("angular_speed", 0.5)
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("pose_topic", "/vehicle_pose")

        self.radius = float(self.get_parameter("radius").value)
        self.angular_speed = float(self.get_parameter("angular_speed").value)
        rate_hz = float(self.get_parameter("rate_hz").value)
        topic = str(self.get_parameter("pose_topic").value)
        if rate_hz <= 0.0 or self.radius <= 0.0:
            raise ValueError("rate_hz and radius must be greater than zero")

        self.publisher = self.create_publisher(VehiclePose, topic, 10)
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)
        self.get_logger().info(f"Publishing a circle on {topic}.")

    def tick(self):
        """Publish the circle pose for the current time."""
        now = self.get_clock().now()
        elapsed = (now - self.start_time).nanoseconds * 1e-9
        phase = self.angular_speed * elapsed

        message = VehiclePose()
        message.x = self.radius * math.cos(phase)
        message.y = self.radius * math.sin(phase)
        # Tangent direction of a counter-clockwise circle, wrapped to [-pi, pi].
        heading = phase + math.pi / 2.0
        message.theta = math.atan2(math.sin(heading), math.cos(heading))
        self.publisher.publish(message)


def main(args=None):
    """Spin the demo publisher until interrupted."""
    rclpy.init(args=args)
    node = None
    try:
        node = DemoPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

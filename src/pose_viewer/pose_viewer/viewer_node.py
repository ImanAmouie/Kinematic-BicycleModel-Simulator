"""ROS 2 node that draws the pose received on a topic (default /vehicle_pose)."""

import math
import threading

import rclpy
from rclpy.node import Node

from viz_interfaces.msg import VehiclePose

from .visualizer import PoseVisualizer


class PoseViewerNode(Node):
    """Subscribe to VehiclePose messages and hand them to the Matplotlib view."""

    def __init__(self):
        """Declare parameters, validate them, and set up the subscription."""
        super().__init__("pose_viewer")

        defaults = {
            "pose_topic": "/vehicle_pose",
            "background_color": "white",
            "x_axis_scale": 10.0,
            "y_axis_scale": 10.0,
            "refresh_rate_hz": 30.0,
            "point_radius": 0.1,
            "point_color": "red",
            "heading_length": 0.6,
            "trail_color": "royalblue",
            "trail_line_width": 1.5,
            "trail_max_points": 20000,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        get = lambda name: self.get_parameter(name).value

        self.pose_topic = str(get("pose_topic"))
        self.refresh_rate = float(get("refresh_rate_hz"))
        x_axis_scale = float(get("x_axis_scale"))
        y_axis_scale = float(get("y_axis_scale"))
        point_radius = float(get("point_radius"))
        heading_length = float(get("heading_length"))
        trail_max_points = int(get("trail_max_points"))

        for name, value in {
            "refresh_rate_hz": self.refresh_rate,
            "x_axis_scale": x_axis_scale,
            "y_axis_scale": y_axis_scale,
            "point_radius": point_radius,
            "heading_length": heading_length,
        }.items():
            if value <= 0.0:
                raise ValueError(f"{name} must be greater than zero")
        if trail_max_points < 2:
            raise ValueError("trail_max_points must be at least 2")

        self.visualizer = PoseVisualizer(
            background_color=get("background_color"),
            point_radius=point_radius,
            point_color=get("point_color"),
            heading_length=heading_length,
            x_axis_scale=x_axis_scale,
            y_axis_scale=y_axis_scale,
            trail_color=get("trail_color"),
            trail_line_width=float(get("trail_line_width")),
            max_points=trail_max_points,
        )

        self.subscription = self.create_subscription(
            VehiclePose, self.pose_topic, self.pose_callback, 10
        )
        self.get_logger().info(
            f"Pose viewer ready; listening on {self.pose_topic} "
            "(x, y in meters, theta in radians). Press 'c' in the window "
            "to clear the trail."
        )

    def pose_callback(self, message: VehiclePose):
        """Validate a pose message and pass it to the view."""
        if not all(math.isfinite(v) for v in (message.x, message.y, message.theta)):
            self.get_logger().warn(
                "Ignoring pose with NaN or infinite values.",
                throttle_duration_sec=2.0,
            )
            return

        # A common mistake is publishing degrees where radians are expected.
        if abs(message.theta) > 4.0 * math.pi:
            self.get_logger().warn(
                f"theta = {message.theta:.1f} is very large. theta must be in "
                "radians, not degrees.",
                throttle_duration_sec=5.0,
            )

        self.visualizer.update_pose(message.x, message.y, message.theta)


def main(args=None):
    """Run ROS callbacks in a worker thread and the Matplotlib GUI on main."""
    rclpy.init(args=args)
    node = None
    spin_thread = None

    try:
        node = PoseViewerNode()
        spin_thread = threading.Thread(
            target=rclpy.spin, args=(node,), daemon=True
        )
        spin_thread.start()
        node.visualizer.run(interval_ms=1000.0 / node.refresh_rate)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if spin_thread is not None and spin_thread.is_alive():
            spin_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()

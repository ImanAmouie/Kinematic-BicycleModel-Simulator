"""Launch the pose viewer with the default YAML configuration."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("pose_viewer"), "config", "viewer.yaml"
    )
    return LaunchDescription([
        Node(
            package="pose_viewer",
            executable="viewer",
            name="pose_viewer",
            output="screen",
            parameters=[config],
        ),
        Node(
            package="bicycle_model",
            executable="model_node",
            name="model_node",
            output="screen",
            parameters=[{'Selector': 1}]
        )
    ])

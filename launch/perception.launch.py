"""Launch the perception (stub) node."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory("openarm_perception"),
        "config", "perception.yaml",
    )
    return LaunchDescription([
        Node(
            package="openarm_perception",
            executable="perception_node",
            name="openarm_perception",
            output="screen",
            parameters=[cfg],
        )
    ])

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("frontier_viewpoint_optimization")) / "config" / "frontier_viewpoint_optimization.yaml"
    return LaunchDescription([
        Node(
            package="frontier_viewpoint_optimization",
            executable="frontier_viewpoint_optimization_node",
            name="frontier_viewpoint_optimization_node",
            output="screen",
            parameters=[str(config)],
        )
    ])

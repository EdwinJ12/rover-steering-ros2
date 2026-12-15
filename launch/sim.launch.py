import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("rover_steering"), "config", "rover.yaml")
    return LaunchDescription(
        [
            Node(package="rover_steering", executable="steering_node", name="rover_steering",
                 parameters=[params], output="screen"),
            Node(package="rover_steering", executable="sim_node", name="rover_sim",
                 parameters=[params], output="screen"),
        ]
    )

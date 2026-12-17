"""Launch file to visualize simple_bot.urdf with joint sliders in RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Resolve the installed URDF path inside share/urdf_tutorial_bot/urdf/
    urdf_file = os.path.join(
        get_package_share_directory("urdf_tutorial_bot"),
        "urdf",
        "simple_bot.urdf",
    )
    # Read the URDF XML as a string to pass via the robot_description parameter
    with open(urdf_file, "r", encoding="utf-8") as infp:
        robot_desc = infp.read()

    return LaunchDescription([
        # Publishes /robot_description and computes /tf & /tf_static from /joint_states
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_desc}],
        ),
        # Provides interactive sliders for non-fixed joints and publishes /joint_states
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            output="screen",
        ),
        # Launches the 3D RViz2 visualizer (set Fixed Frame to base_link and add RobotModel)
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
        ),
    ])
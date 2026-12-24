"""Launch the full differential-drive simulation, perception, Polar PI controller, and RViz2 stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Locate installed share directories for URDF/RViz assets and YAML parameters
    urdf_pkg_share = get_package_share_directory("urdf_tutorial_bot")
    params_pkg_share = get_package_share_directory("cpp_parameters")

    urdf_file = os.path.join(urdf_pkg_share, "urdf", "simple_bot.urdf")
    rviz_config = os.path.join(urdf_pkg_share, "rviz", "trackin_view.rviz")
    default_config = os.path.join(params_pkg_share, "config", "robot_config.yaml")

    # Load URDF XML to pass as the robot_description parameter
    with open(urdf_file, "r", encoding="utf-8") as infp:
        robot_desc = infp.read()

    # Optional CLI launch arguments for overriding YAML config or toggling RViz2
    config_file_arg = DeclareLaunchArgument(
        "config_file",
        default_value = default_config,
        description= "Path to YAML parameter file for perception and Polar PI controller"
    )

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value = "true",
        description = "Launch RViz2 with trackin_view.rviz when set to true"
    )

    config_file = LaunchConfiguration("config_file")
    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription([
        config_file_arg,
        use_rviz_arg,
        # Publishes /robot_description and static/joint-driven TF frames from simple_bot.urdf
        # ParameterValue(..., value_type=str) prevents YAML parsing of XML colons in comments
        Node(
            package = "robot_state_publisher",
            executable = "robot_state_publisher",
            name = "robot_state_publisher",
            output = "screen",
            parameters = [
                {"robot_description": ParameterValue(robot_desc, value_type = str)}
            ],
        ),
        # Simulates differential-drive kinematics (/cmd_vel -> /tf odom->base_link & /joint_states)
        Node(
            package = "cpp_tf2_demo",
            executable = "diff_drive_sim_node",
            name = "diff_drive_sim_node",
            output = "screen",
            emulate_tty = True
        ),
        # Simulates target orbit and publishes /detected_obstacle + /target_marker
        Node(
            package = "cpp_tf2_demo",
            executable = "obstacle_perception_node",
            name = "obstacle_perception_node",
            output = "screen",
            emulate_tty = True,
            parameters = [config_file],
        ),
        # Closed-loop polar PI tracker (/detected_obstacle -> /cmd_vel, toggled via /set_tracking_mode)
        Node(
            package = "demo_talker",
            executable = "polar_pi_controller_node",
            name = "polar_pi_controlller_node",
            output = "screen",
            emulate_tty = True,
            parameters = [config_file],
        ),
        # Optional 3D visualization preloaded with trackin_view.rviz
        Node(
            package = "rviz2",
            executable = "rviz2",
            name = "rviz2",
            output = "screen",
            arguments = ["-d", rviz_config],
            condition = IfCondition(use_rviz),
        ),
    ])
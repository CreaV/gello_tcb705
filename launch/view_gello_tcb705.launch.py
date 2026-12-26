"""Launch RViz2 + robot_state_publisher + joint_state_publisher_gui for GELLO TCB705."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("gello_tcb705")
    urdf_path = os.path.join(pkg_share, "urdf", "gello_tcb705.urdf")
    rviz_path = os.path.join(pkg_share, "rviz", "gello_tcb705.rviz")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()

    use_gui_arg = DeclareLaunchArgument(
        "use_gui",
        default_value="true",
        description="Launch joint_state_publisher_gui sliders (set false when driven by /joint_states)",
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    jsp_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        condition=IfCondition(LaunchConfiguration("use_gui")),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_path],
    )

    return LaunchDescription([use_gui_arg, rsp_node, jsp_gui_node, rviz_node])

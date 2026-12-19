#!/usr/bin/env python3
"""
Robot bring-up (hardware): base + arm + web UI + grasp_server + battery OLED.

``unified.launch.py`` with MoveIt, the web control UI and the chosen servo
backend, plus ``grasp_server`` so the web Grab button (/grasp_object) works.
The stereo camera is NOT started here (it runs under system ROS, see
tools/camera_sys.sh); nor is navigation (started from the web UI).

Args:
----
  hardware     (serial)  serial = real Feetech servos; mock = dry runs / mapping
  enable_lidar (true)    start the RPLidar
  enable_imu   (true)    start the IMU
  map_name     (jetank_map)  map name for web-control saves (forwarded to
                             unified; only effective once web_control.launch.py
                             declares map_name, plan F5.2)

"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    ros_main = get_package_share_directory("jetank_ros_main")
    manipulation = get_package_share_directory("jetank_manipulation")
    grasp_poses_yaml = os.path.join(manipulation, "config", "grasp_poses.yaml")

    unified = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_main, "launch", "unified.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "false",
            "hardware": LaunchConfiguration("hardware"),
            "enable_moveit": "true",
            "enable_perception": "false",
            "enable_web_control": "true",
            "enable_navigation": "false",
            "enable_lidar": LaunchConfiguration("enable_lidar"),
            "enable_imu": LaunchConfiguration("enable_imu"),
            "map_name": LaunchConfiguration("map_name"),
        }.items(),
    )

    # gripper_action: on hardware the GripperCommand server lives at
    # /controller_manager/gripper_cmd (controller_manager version skew; see
    # mobile_grasp_hw.launch.py).
    grasp = Node(
        package="jetank_manipulation",
        executable="grasp_server",
        name="grasp_server",
        parameters=[
            grasp_poses_yaml,
            {"use_sim_time": False},
            {"gripper_action": "/controller_manager/gripper_cmd"},
        ],
        output="screen",
    )

    # Battery level on the 128x32 OLED on the robot's back (I2C bus 7, 0x3C).
    battery_oled = Node(
        package="jetank_ros_main",
        executable="battery_oled",
        name="battery_oled",
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "hardware", default_value="serial", choices=["mock", "serial"],
            description="serial = real servos; mock = dry runs"),
        DeclareLaunchArgument("enable_lidar", default_value="true"),
        DeclareLaunchArgument("enable_imu", default_value="true"),
        DeclareLaunchArgument("map_name", default_value="jetank_map"),
        unified,
        grasp,
        battery_oled,
    ])

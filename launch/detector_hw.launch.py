#!/usr/bin/env python3
"""
Hardware sock detector (single definition).

Used by ``pixi run detector`` and by ``mobile_grasp_hw.launch.py`` (when
``start_detector:=true``). Topic names come from the system topic contract
(config/topics.yaml). The detector reads the raw-left compressed stream
(``input_compressed:=true``, needs jetank_detection's ``input_compressed``
parameter, plan F6.3).

Args:
----
  model_path_real (/home/koen/models/sock_real.pt)  real model
  confidence      (0.5)   detector confidence
  autostart       (true)  poll, configure and activate /sock_detector

"""

from jetank_ros_main.sock_detector_autostart import sock_detector_autostart
from jetank_ros_main.topics import (
    camera_left_raw,
    detections_socks,
    detections_socks_debug,
)

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # detect_real.launch.py declares no launch args for the output topics, so
    # they ride a scoped SetParameter.
    detector = GroupAction([
        SetParameter(name="detections_topic", value=detections_socks()),
        SetParameter(name="debug_image_topic", value=detections_socks_debug()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("jetank_detection"), "launch",
                     "detect_real.launch.py"]
                )
            ),
            launch_arguments={
                "input_image_topic": camera_left_raw(),
                "input_compressed": "true",
                "model_path_real": LaunchConfiguration("model_path_real"),
                "confidence": LaunchConfiguration("confidence"),
                "continuous": "true",
            }.items(),
        ),
    ])

    autostart = sock_detector_autostart(
        condition=IfCondition(LaunchConfiguration("autostart")))

    return LaunchDescription([
        DeclareLaunchArgument(
            "model_path_real", default_value="/home/koen/models/sock_real.pt"),
        DeclareLaunchArgument("confidence", default_value="0.5"),
        DeclareLaunchArgument(
            "autostart", default_value="true",
            description="Configure and activate /sock_detector once it exists"),
        detector,
        autostart,
    ])

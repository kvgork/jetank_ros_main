#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Declare launch arguments
    # Config lives with the node it configures (jetank_motor_control), not
    # here -- co-locating them keeps the declared parameter names and the
    # YAML keys that set them from drifting apart unnoticed.
    config = os.path.join(
        get_package_share_directory('jetank_motor_control'),
        'config',
        'motor_params.yaml'
    )

    # Robot controller node
    robot_controller_node = Node(
        package='jetank_motor_control',
        executable='robot_controller',
        name='robot_controller',
        parameters=[config],
        output='screen',
        emulate_tty=True,
        respawn=True,
        respawn_delay=0.2
    )

    # When the node dies (crash / kill -9) force every PCA9685 output off:
    # ALL_LED_OFF_H (0xFD) bit 4 = full-off. Runs via sh so a missing i2cset
    # only logs and never fails the launch. Fires on every exit, including
    # the ones that precede a respawn. Absolute path: bringup.sh's PATH has
    # no /usr/sbin, so a bare `i2cset` was never found there.
    all_off = ExecuteProcess(
        cmd=[
            'sh', '-c',
            '/usr/sbin/i2cset -y 7 0x60 0xfd 0x10 '
            '&& echo "[motor_controller.launch] PCA9685 outputs forced off" '
            '|| echo "[motor_controller.launch] i2cset unavailable or failed; '
            'PCA9685 outputs NOT forced off"; true',
        ],
        name='pca9685_alloff',
        output='screen',
    )
    all_off_on_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_controller_node,
            on_exit=[all_off],
        )
    )

    return LaunchDescription([
        robot_controller_node,
        all_off_on_exit,
    ])

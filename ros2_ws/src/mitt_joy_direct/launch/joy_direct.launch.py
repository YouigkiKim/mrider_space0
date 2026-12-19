# Copyright 2026 MRider contributors
# SPDX-License-Identifier: Apache-2.0
"""Gamepad -> /mitt/dbw/command directly (firmware closed-loop bench test).

    ros2 launch mitt_joy_direct joy_direct.launch.py
    ros2 launch mitt_joy_direct joy_direct.launch.py speed_fwd_max:=0.0 speed_rev_max:=0.0  # steering only

Starts joy_node and joy_direct. The micro-ROS agent is started separately
(firmware/mitt_dbw: one program on the serial port at a time). Run it from a
terminal with ROS_LOCALHOST_ONLY=0 after setup_env.sh: the agent ignores =1, so
with =1 /mitt/dbw/status never arrives and joy_direct only ever sends stop.

Defaults are for the Logitech F710 with its back switch on D, measured on this
team's pad 2026-12-20: right stick left-right = axis 2, left stick fore-aft =
axis 1, LB = button 4. In X mode the steering stick is axis 3 and axis 2 is a
trigger: axis_steer:=3 no_link_check:=false.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = [
    ('axis_steer', '2', int, 'steering stick axis (D mode right stick left-right)'),
    ('axis_speed', '1', int, 'speed stick axis (left stick fore-aft)'),
    ('deadman_button', '4', int, 'deadman button (LB); nothing moves unless held'),
    ('steer_left_max_deg', '14.0', float, 'full left stick, deg (firmware target limit ~+14.0)'),
    ('steer_right_max_deg', '18.9', float, 'full right stick, deg (firmware target limit ~-18.9)'),
    ('speed_fwd_max', '0.3', float, 'full forward stick, m/s (firmware cap 1.0)'),
    ('speed_rev_max', '0.2', float, 'full back stick, m/s (firmware cap 0.5)'),
    ('no_link_check', 'true', bool, 'stop on all four stick axes +1.0 (D mode no-link); false in X mode'),
]


def generate_launch_description():
    decls = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, _, h in ARGS]
    params = {n: ParameterValue(LaunchConfiguration(n), value_type=t) for n, _, t, _ in ARGS}
    return LaunchDescription(decls + [
        Node(
            package='joy', executable='joy_node', name='joy_node',
            # 20 Hz repeat while nothing changes, so joy_direct's 0.25 s /joy
            # timeout trips only when joy_node or the USB receiver is gone. A pad
            # that loses its radio link keeps being re-published unchanged; that
            # case is joy_direct's frozen-report and no-link rules (mapping.py).
            parameters=[{'deadzone': 0.05, 'autorepeat_rate': 20.0}],
        ),
        Node(
            package='mitt_joy_direct', executable='joy_direct', name='joy_direct',
            output='screen', parameters=[params],
        ),
    ])

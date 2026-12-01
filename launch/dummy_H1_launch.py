# Copyright (c) 2026-2026 Adorno-Lab software developments
#
#    This file is part of sas_robot_driver_unitree_h1.
#
#    This is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    This software is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with this software.  If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: Daniel S. J. Derwent, email: daniel.derwent@manchester.ac.uk
#   based on the version of this file in the unitree B1 driver by Juan Jose Quiroz Omana
#   https://github.com/Adorno-Lab/sas_robot_driver_unitree_h1/tree/main
#
# ################################################################

"""
This launch file is for simulation purposes only. It launches the driver in simulation mode.
This disables some safety features and measures that ensure the hardware connection
is stable and maintained. Therefore, this launch file should NEVER be used for a real robot.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument


def generate_launch_description():

    return LaunchDescription(
        [
            DeclareLaunchArgument("sigterm_timeout", default_value="30"),
            Node(
                package="sas_robot_driver_unitree_h1",
                executable="sas_robot_driver_unitree_h1_node",
                name="Dummy",
                namespace="sas_h1",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "robot_name": "Dummy",
                        "thread_sampling_time_sec": 0.002,
                        "twist_timeout_sec": 0.2,
                        "mode": "position_controlled",
                        "ENTER_DAMPING_MODE_ON_DEINIT": False,
                        "network_interface": "lo",  # this interface chosen because it exists for most linux systems/containers, and is unlikely to have a real robot connected to it.
                        "DUMMY_MODE": True,
                        "enable_camera": False,
                        # "ROBOT_IP": "192.168.8.226", #192.168.123.220
                        # "ROBOT_PORT": 8082,
                    }
                ],
            ),
        ]
    )

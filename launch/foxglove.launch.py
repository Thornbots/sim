# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

import socket

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch_ros.actions import Node


def _port_in_use(port):
    with socket.socket() as s:
        s.settimeout(0.5)
        return s.connect_ex(('127.0.0.1', port)) == 0


def _bridge(context):
    port = int(context.launch_configurations['port'])
    if _port_in_use(port):
        return [LogInfo(msg=f'foxglove: port {port} already serving, not starting another')]
    # Publishes nothing on purpose: its publishers keep the bridge's subscriptions latched
    # across stack restarts.
    holder = Node(package='sim', executable='latch_holder', output='log')
    return [holder, Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='log',
        parameters=[{
            'port': port,
            'address': context.launch_configurations['address'],
            'use_sim_time': True,
            'capabilities': ['assets'],  # read-only: viewers can't disturb a running test
        }],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('address', default_value='0.0.0.0',
                              description='Interface to listen on; 0.0.0.0 is all'),
        OpaqueFunction(function=_bridge),
    ])

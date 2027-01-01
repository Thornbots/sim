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

from launch_ros.actions import Node

from sim.dds_switch import udp_env


def clock_bridge_node(topic='/clock', condition=None):
    return Node(
        package='sim',
        executable='gz_bridge',
        name='clock_bridge',
        output='screen',
        arguments=[topic + '@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        remappings=[(topic, '/clock')],
        condition=condition,
        parameters=[{'use_sim_time': False}],
        # UDP only: a departed reader's SHM port can block all clock publication.
        additional_env=udp_env(),
    )

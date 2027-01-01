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

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument, SetEnvironmentVariable, UnsetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression

REMOTE_DDS_DEFAULT = EnvironmentVariable('THORNBOTS_REMOTE_DDS', default_value='false')
FOXGLOVE_DEFAULT = EnvironmentVariable('THORNBOTS_FOXGLOVE', default_value='false')
# Declared or not, an argument given on the command line or the environment wins.
_REMOTE = ["'", LaunchConfiguration('remote_dds', default=REMOTE_DDS_DEFAULT),
           "'.lower() in ('1', 'true')"]


def _thornbots_config(name):
    return os.path.join(get_package_share_directory('thornbots_pkg'), 'config', name)


def remote_dds_argument():
    return DeclareLaunchArgument(
        'remote_dds', default_value=REMOTE_DDS_DEFAULT,
        description='true/false, default $THORNBOTS_REMOTE_DDS or false. Off keeps DDS on '
        "this machine; on restores the container profile with the robots' Tailscale peers")


def dds_environment():
    on, off = IfCondition(PythonExpression(_REMOTE)), UnlessCondition(PythonExpression(_REMOTE))
    return [
        # ROS_LOCALHOST_ONLY=1 overrides the range and adds SHM.
        UnsetEnvironmentVariable('ROS_LOCALHOST_ONLY'),
        UnsetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', condition=off),
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE', _thornbots_config('fastdds_local.xml'),
            condition=off),
        UnsetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', condition=on),
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE',
            EnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                                default_value='/etc/fastdds/profile.xml'),
            condition=on),
    ]


def udp_profile():
    base = os.path.join(get_package_share_directory('thornbots_pkg'), 'config',
                        'fastdds_udp_only')
    return PythonExpression(["'", base, "' + ('' if ", *_REMOTE, " else '_local') + '.xml'"])


def udp_env():
    """SYSTEM_DEFAULT: any discovery range would add SHM back to the UDP-only profile."""
    return {'FASTRTPS_DEFAULT_PROFILES_FILE': udp_profile(),
            'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SYSTEM_DEFAULT',
            'ROS_LOCALHOST_ONLY': ''}

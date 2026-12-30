# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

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

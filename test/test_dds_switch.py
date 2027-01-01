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

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

from sim.dds_switch import (
    dds_environment, FOXGLOVE_DEFAULT, remote_dds_argument, udp_env, udp_profile)


def _perform(context, value):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def _resolve(environment, arguments=None):
    saved = dict(os.environ)
    os.environ.clear()
    os.environ.update(environment, AMENT_PREFIX_PATH=saved['AMENT_PREFIX_PATH'])
    try:
        context = LaunchContext()
        context.launch_configurations.update(arguments or {})
        remote_dds_argument().visit(context)
        for action in dds_environment():
            action.visit(context)
        return (dict(context.environment),
                _perform(context, udp_profile()),
                {k: _perform(context, v) for k, v in udp_env().items()},
                _perform(context, FOXGLOVE_DEFAULT))
    finally:
        os.environ.clear()
        os.environ.update(saved)


def test_defaults_keep_dds_and_foxglove_off():
    environment, profile, pinned, foxglove = _resolve(
        {'FASTRTPS_DEFAULT_PROFILES_FILE': '/etc/fastdds/profile.xml', 'ROS_LOCALHOST_ONLY': '1'})
    assert 'ROS_LOCALHOST_ONLY' not in environment
    assert pinned['ROS_LOCALHOST_ONLY'] == ''
    assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in environment
    assert environment['FASTRTPS_DEFAULT_PROFILES_FILE'].endswith('config/fastdds_local.xml')
    assert profile.endswith('fastdds_udp_only_local.xml')
    assert pinned['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SYSTEM_DEFAULT'
    assert foxglove == 'false'


def test_remote_dds_on_by_argument_or_environment():
    for environment, arguments in (({}, {'remote_dds': 'true'}),
                                   ({'THORNBOTS_REMOTE_DDS': '1'}, {})):
        environment, profile, _, _ = _resolve(
            dict(environment, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'), arguments)
        assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in environment
        assert environment['FASTRTPS_DEFAULT_PROFILES_FILE'] == '/etc/fastdds/profile.xml'
        assert profile.endswith('fastdds_udp_only.xml')


def test_foxglove_environment_default():
    assert _resolve({'THORNBOTS_FOXGLOVE': 'true'})[3] == 'true'
    assert isinstance(remote_dds_argument(), DeclareLaunchArgument)

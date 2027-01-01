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

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from sim.suite_exit import finish_suite


def _probe(context):
    code = context.launch_configurations['code']
    child = ExecuteProcess(cmd=['sh', '-c', f'exit {int(code)}'])
    handler = RegisterEventHandler(OnProcessExit(
        target_action=child,
        on_exit=lambda event, context: finish_suite(event, context, 'probe')))
    return [handler, child]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('code', default_value='0'),
                              OpaqueFunction(function=_probe)])

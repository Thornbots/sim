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
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.utilities import perform_substitutions
import pytest


def actions(**arguments):
    path = Path(get_package_share_directory('sim')) / 'launch' / 'localization_tests.launch.py'
    spec = importlib.util.spec_from_file_location('localization_tests_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    result = []
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(context)
        elif isinstance(action, OpaqueFunction):
            result = action.execute(context)
    return context, result


CASES = pytest.mark.parametrize('arguments, expected', [
    ({}, '2'),
    ({'scenario': 'jerk_with_motion'}, '2'),
    ({'real_time_factor': '0'}, '0'),
    ({'real_time_factor': '1.5'}, '1.5'),
    ({'suite': 'ekf'}, '0'),
    ({'suite': 'ekf', 'real_time_factor': '2'}, '2')])


@CASES
def test_suite_gets_the_cap(arguments, expected):
    context, result = actions(**arguments)
    process = next(a for a in result if isinstance(a, ExecuteProcess))
    cmd = [perform_substitutions(context, part) for part in process.cmd]
    assert cmd[cmd.index('--real-time-factor') + 1] == expected


@CASES
def test_hand_run_stack_gets_the_cap(arguments, expected):
    _, result = actions(run_tests='false', part='sim', headless='true', **arguments)
    sim = next(a for a in result if isinstance(a, IncludeLaunchDescription))
    assert dict(sim.launch_arguments)['real_time_factor'] == expected

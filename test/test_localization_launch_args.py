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
"""localization_tests.launch.py caps the drift suite's sim speed unless told otherwise."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.utilities import perform_substitutions
import pytest


def actions(**arguments):
    """Return (context, actions) of `localization_tests.launch.py name:=value ...`."""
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

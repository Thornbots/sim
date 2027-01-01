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
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
import pytest


def latencies(**arguments):
    path = Path(get_package_share_directory('sim')) / 'launch' / 'mcb.launch.py'
    spec = importlib.util.spec_from_file_location('mcb_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(context)
        elif isinstance(action, OpaqueFunction):
            stack = action.execute(context)
    timer = next(a for a in stack if isinstance(a, TimerAction))
    robot = next(a for a in timer.actions if isinstance(a, IncludeLaunchDescription))
    tracker = dict(robot.launch_arguments)['camera_latency_s']
    return (float(context.launch_configurations['cv_camera_latency_s']),
            float(perform_substitutions(context, normalize_to_list_of_substitutions(tracker))))


@pytest.mark.parametrize('arguments, expected', [
    ({}, (0.0, 0.0)),
    ({'cv_camera_latency_s': '0.03'}, (0.03, 0.03)),
    ({'cv_camera_latency_s': '0.03', 'camera_latency_s': '0'}, (0.03, 0.0))])
def test_tracker_undoes_the_detectors_latency(arguments, expected):
    assert latencies(**arguments) == expected

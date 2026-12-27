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

"""mcb.launch.py gives the detector and target_tracker the same camera latency."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
import pytest


def latencies(**arguments):
    """Return (detector, tracker) latency for `ros2 launch sim mcb.launch.py name:=value ...`."""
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
    # sim.launch.py is included unscoped, so it reads this configuration itself.
    return (float(context.launch_configurations['cv_camera_latency_s']),
            float(perform_substitutions(context, normalize_to_list_of_substitutions(tracker))))


@pytest.mark.parametrize('arguments, expected', [
    ({}, (0.0, 0.0)),
    ({'cv_camera_latency_s': '0.03'}, (0.03, 0.03)),
    ({'cv_camera_latency_s': '0.03', 'camera_latency_s': '0'}, (0.03, 0.0))])
def test_tracker_undoes_the_detectors_latency(arguments, expected):
    assert latencies(**arguments) == expected

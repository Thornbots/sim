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

"""A Ctrl-C while estimation.launch.py is still starting processes ends the launch."""
import os
import signal
import subprocess
import sys

# Launches the real file with `sleep` in place of each node, and interrupts itself in
# the task that starts the first one: where a Ctrl-C in the first second lands.
DRIVER = """
import asyncio.unix_events, os, signal, subprocess
from types import SimpleNamespace
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

started = []


def interrupted_popen(args, **kwargs):
    child = subprocess.Popen(['sleep', '120'], **kwargs)
    started.append(child.pid)
    print('started', child.pid, flush=True)
    if len(started) == 1:
        os.kill(os.getpid(), signal.SIGINT)
    return child


# Only launch's own spawns: xacro still runs for robot_description.
asyncio.unix_events.subprocess = SimpleNamespace(**{**vars(subprocess),
                                                    'Popen': interrupted_popen})
service = LaunchService(noninteractive=True)
service.include_launch_description(LaunchDescription([IncludeLaunchDescription(
    PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('sim'), 'launch', 'estimation.launch.py')),
    launch_arguments={'headless': 'true', 'foxglove': 'false',
                      'run_tests': 'false'}.items())]))
service.run()
print('launch ended', flush=True)
"""


def test_interrupt_while_starting_ends_the_launch(tmp_path):
    log = tmp_path / 'launch.log'
    with log.open('w') as out:
        launch = subprocess.Popen([sys.executable, '-c', DRIVER], stdout=out,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        try:
            launch.wait(timeout=30)
        except subprocess.TimeoutExpired:
            pass
        finally:
            ended = launch.poll() is not None
            try:
                os.killpg(launch.pid, signal.SIGKILL)  # also any node the launch left behind
                survivors = True
            except ProcessLookupError:
                survivors = False
            launch.wait()
    text = log.read_text()
    assert 'started' in text, text
    assert ended and 'launch ended' in text, 'launch hung after the interrupt:\n' + text
    assert not survivors, 'the launch left processes behind:\n' + text

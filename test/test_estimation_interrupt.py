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
import signal
import subprocess
import sys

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
                os.killpg(launch.pid, signal.SIGKILL)
                survivors = True
            except ProcessLookupError:
                survivors = False
            launch.wait()
    text = log.read_text()
    assert 'started' in text, text
    assert ended and 'launch ended' in text, 'launch hung after the interrupt:\n' + text
    assert not survivors, 'the launch left processes behind:\n' + text

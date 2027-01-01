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

from ament_index_python.packages import get_package_prefix

from launch.actions import EmitEvent, LogInfo
from launch.events import Shutdown


def suite_command(executable):
    return [os.path.join(get_package_prefix('sim'), 'lib', 'sim', executable)]


def leave_sigint_to_launch(context):
    """Not a no-op: launch reads SIGINT from the wakeup fd, and this replaces KeyboardInterrupt."""
    signal.signal(signal.SIGINT, lambda signum, frame: None)


def finish_suite(event, context, name):
    if event.returncode:
        raise RuntimeError(f'{name} tests failed with code {event.returncode}')
    return [LogInfo(msg=f'{name} tests exited with code 0'),
            EmitEvent(event=Shutdown(reason=f'{name} tests finished'))]

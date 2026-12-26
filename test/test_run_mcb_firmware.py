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

"""run_mcb_firmware.sh launches the firmware it has just built."""
from pathlib import Path
import shutil
import subprocess

import pytest

SCRIPT = Path(__file__).parents[1] / 'tools' / 'run_mcb_firmware.sh'
STUB = '#!/bin/bash\nprintf "%s\\n" "$(basename "$0")" "$@" --- >> "$CALLS"\n'


@pytest.fixture
def run(tmp_path):
    """Run a copy of the script in a workspace whose container commands only log themselves."""
    root = tmp_path / 'src'
    for path in ('sim/tools', 'isaac_ros_common/scripts', 'bin',
                 'firmware/MCBV3/MCB-project/src/hosted',
                 'firmware/MCBV3/taproot-scripts/scons-tools'):
        (root / path).mkdir(parents=True)
    (root / 'firmware/MCBV3/MCB-project/src/hosted/main.cpp').touch()
    scripts = root / 'isaac_ros_common/scripts'
    (scripts / 'container.sh').write_text('CONTAINER=test\ncontainer_running() { true; }\n')
    for stub in (scripts / 'dexec.sh', root / 'bin/docker'):
        stub.write_text(STUB)
        stub.chmod(0o755)
    (scripts / 'kill_launch.sh').write_text('#!/bin/bash\necho PID\n')
    (scripts / 'kill_launch.sh').chmod(0o755)
    # Not every image has shasum; the tag's value does not matter here.
    (root / 'bin/shasum').write_text('#!/bin/bash\necho 0123456789abcdef\n')
    (root / 'bin/shasum').chmod(0o755)
    shutil.copy(SCRIPT, root / 'sim/tools')
    calls = tmp_path / 'calls'
    calls.touch()

    def execute(*arguments):
        result = subprocess.run(
            [str(root / 'sim/tools' / SCRIPT.name), *arguments], capture_output=True, text=True,
            env={'PATH': f'{root / "bin"}:/usr/bin:/bin', 'CALLS': str(calls)}, check=False)
        return result, [c.split('\n') for c in calls.read_text().split('\n---\n') if c]

    return execute


def launch_arguments(calls):
    return [argument for argument in calls[-1] if ':=' in argument]


def test_launch_names_the_hosted_build_in_the_cache(run):
    result, calls = run('drive:=simple')
    assert result.returncode == 0, result.stderr
    assert launch_arguments(calls) == [
        'backend:=hosted',
        'firmware_binary:=/tmp/mcb-worktree-0123456789ab/firmware/MCBV3/MCB-project/'
        'build/sim/scons-release/MCB-project.elf',
        'drive:=simple']


def test_the_users_arguments_win(run):
    result, calls = run('backend:=renode', 'firmware_binary:=/tmp/board.elf')
    assert result.returncode == 0, result.stderr
    # ros2 launch keeps the last value of a repeated argument.
    assert launch_arguments(calls)[-2:] == ['backend:=renode', 'firmware_binary:=/tmp/board.elf']


def test_the_board_backend_needs_its_own_elf(run):
    result, calls = run('backend:=renode')
    assert result.returncode == 2
    assert 'firmware_binary' in result.stderr
    assert not calls


def test_build_only_launches_nothing(run):
    result, calls = run('--build-only')
    assert result.returncode == 0, result.stderr
    assert not any(':=' in argument for call in calls for argument in call)

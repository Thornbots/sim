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

"""sim.launch.py spawns the robot inside the world it was given."""
import importlib.util
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest

SHARE = Path(get_package_share_directory('sim'))


def spawn(**arguments):
    spec = importlib.util.spec_from_file_location('sim_launch', SHARE / 'launch' / 'sim.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(context)
    return tuple(float(context.launch_configurations[axis]) for axis in 'xy')


def field_bounds(world):
    """Return the (min, max) x and y of the field's binary STL in world coordinates."""
    model = ET.parse(SHARE / 'world' / world).find('world/model')
    offset = [float(v) for v in model.findtext('pose').split()[:2]]
    uri = model.findtext('link/collision/geometry/mesh/uri')
    data = (SHARE / uri.removeprefix('model://sim/')).read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    corners = [struct.unpack_from('<9f', data, 84 + 50 * i + 12) for i in range(count)]
    return [(min(min(c[a::3]) for c in corners) + offset[a],
             max(max(c[a::3]) for c in corners) + offset[a]) for a in range(2)]


def test_the_default_field_keeps_its_start():
    assert spawn() == (5.25, -3.0)


def test_another_world_spawns_on_its_own_pad():
    world = 'Spooky_Scrim_2v2.sdf'
    position = spawn(world=str(SHARE / 'world' / world))
    assert position == (3.692, 0.0)
    for value, (low, high) in zip(position, field_bounds(world)):
        assert low + .3 < value < high - .3


@pytest.mark.parametrize('world', ['Spooky_Scrim_2v2.sdf', 'ARCC_S2_3v3.sdf'])
def test_an_explicit_spawn_wins(world):
    assert spawn(world=str(SHARE / 'world' / world), x='1.0', y='-1.0') == (1.0, -1.0)

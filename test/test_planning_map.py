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

"""Not redundant with sentry_localization's copy, whose CI skips sim-only changes."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
from PIL import Image
import pytest
import yaml

WORLD = Path(__file__).resolve().parents[1] / 'world/ARCC_S2_3v3.sdf'


@pytest.mark.parametrize('team', ['red', 'blue'])
def test_the_field_mesh_still_gives_the_installed_planning_map(team):
    """On failure rerun sentry_localization's tools/planning_map.py and check the diff."""
    share = Path(get_package_share_directory('sentry_localization'))
    spec = importlib.util.spec_from_file_location(
        'planning_map', share / 'tools/planning_map.py')
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    config = yaml.safe_load((share / 'map/planning_map.yaml').read_text())
    meta = yaml.safe_load((share / f'map/planning_{team}.yaml').read_text())
    with Image.open(share / 'map' / meta['image']) as image:
        saved = np.asarray(image)
    np.testing.assert_array_equal(tool.generate(WORLD, config, meta, saved.shape)[team], saved)

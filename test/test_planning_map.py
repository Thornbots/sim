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

"""
The planning maps waypoint_nav uses still match the field sim collides with.

sentry_localization has the same test, but its CI does not run when only sim changes.
"""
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

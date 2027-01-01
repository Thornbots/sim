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

"""Mirrors include/sim/field.hpp."""
import os
import xml.etree.ElementTree as ET

WORLD = 'field'  # every field SDF's <world name>
RED_START = (-5.25, -3.0)
BLUE_START = (5.25, -3.0)
LOOP_CENTRE = (1.55, -1.0)
# red mirrors x
OTHER_BLUE_STARTS = {'Spooky_Scrim_2v2.sdf': (3.692, 0.0)}


def world_path(suffix):
    return f'/world/{WORLD}/{suffix}'


def default_world(pkg_share):
    sdf = ET.parse(os.path.join(pkg_share, 'world', 'model.config')).findtext('sdf')
    if not sdf:
        raise RuntimeError('world/model.config has no <sdf>')
    return os.path.join(pkg_share, 'world', sdf.strip())


def blue_start(world):
    return OTHER_BLUE_STARTS.get(os.path.basename(world), BLUE_START)


def team_start_args():
    return {'red_start_x': str(RED_START[0]), 'red_start_y': str(RED_START[1]),
            'blue_start_x': str(BLUE_START[0]), 'blue_start_y': str(BLUE_START[1])}

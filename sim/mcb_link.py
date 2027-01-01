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
import re


def default_mcb_link():
    tag = '-'.join(re.sub(r'[^A-Za-z0-9_.]', '_', os.environ.get(name) or default)
                   for name, default in (('GZ_PARTITION', 'default'), ('ROS_DOMAIN_ID', '0')))
    return f'/tmp/mcb_emulator_pty-{tag}'

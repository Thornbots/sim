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

import importlib.util
import os
import shutil

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch.actions import ExecuteProcess

GZ_VERSION = '8'


def _ros_gz_paths():
    path = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    spec = importlib.util.spec_from_file_location('ros_gz_sim_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.GazeboRosPaths.get_paths()


def _gz_env():
    model_paths, plugin_paths = _ros_gz_paths()
    return {
        'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join([
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
            os.environ.get('LD_LIBRARY_PATH', ''),
            plugin_paths]),
        'GZ_SIM_RESOURCE_PATH': os.pathsep.join([
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''), model_paths]),
    }


def gz_sim_process(arguments, name='gazebo_gui'):
    gz = shutil.which('gz')
    if gz is None:
        raise RuntimeError('gz is not on PATH; run install-sim.sh first')
    return ExecuteProcess(
        cmd=['ruby', gz, 'sim', *arguments, '--force-version', GZ_VERSION],
        name=name, output='screen', additional_env=_gz_env(), shell=False)


def gz_server_process(world, run=True, name='gazebo'):
    server = os.path.join(get_package_prefix('sim'), 'lib', 'sim', 'gz_server')
    return ExecuteProcess(
        cmd=[server, world, *(['-r'] if run else [])],
        name=name, output='screen', additional_env=_gz_env(), shell=False)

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

"""Every e2e.launch.py argument reaches the stack its suite launches, or is refused."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.utilities import perform_substitutions
import pytest


@pytest.fixture(scope='module')
def e2e():
    path = Path(get_package_share_directory('sim')) / 'launch' / 'e2e.launch.py'
    spec = importlib.util.spec_from_file_location('e2e_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def suite_command(e2e, **arguments):
    """Return the suite's command line for `ros2 launch sim e2e.launch.py name:=value ...`."""
    context = LaunchContext()
    context.launch_configurations.update(headless='true', **arguments)
    for action in e2e.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(context)
        elif isinstance(action, OpaqueFunction):
            suite = next(a for a in action.execute(context) if isinstance(a, ExecuteProcess))
            return [perform_substitutions(context, part) for part in suite.cmd]


def test_every_declared_argument_has_one_route(e2e):
    declared = {action.name for action in e2e.generate_launch_description().entities
                if isinstance(action, DeclareLaunchArgument)}
    groups = [e2e.SUITE_OPTIONS, e2e.STACK_ARGS, e2e.REFUSED_ARGS]
    assert set().union(*groups) == declared
    assert sum(map(len, groups)) == len(declared)


def test_defaults_forward_nothing(e2e):
    assert '--stack-arg' not in suite_command(e2e)


@pytest.mark.parametrize('name, value', [
    ('firmware_binary', '/tmp/missing.elf'), ('foxglove', 'true'), ('referee_hud', 'false'),
    ('mcb_device_link', '/tmp/other_pty'), ('producer_chains', 'false'),
    ('epoch_startup_timeout_s', '300'), ('amcl_seed', '7'), ('detector_noise', 'true')])
def test_stack_arguments_reach_the_suites_stack(e2e, name, value):
    command = suite_command(e2e, **{name: value})
    assert command[command.index('--stack-arg') + 1] == f'{name}:={value}'


def installed_auto_launch(e2e, monkeypatch, tmp_path, *names):
    """Install a thornbots_pkg whose auto.launch.py declares only these arguments."""
    (tmp_path / 'launch').mkdir()
    (tmp_path / 'launch/auto.launch.py').write_text(
        'from launch import LaunchDescription\n'
        'from launch.actions import DeclareLaunchArgument\n\n\n'
        'def generate_launch_description():\n    return LaunchDescription([\n'
        f'        DeclareLaunchArgument(name) for name in {names!r}])\n')
    monkeypatch.setattr(e2e, 'get_package_share_directory', lambda package: (
        str(tmp_path) if package == 'thornbots_pkg' else get_package_share_directory(package)))


@pytest.mark.parametrize('run_tests', ['true', 'false'])
@pytest.mark.parametrize('name, declared', [
    ('enable_lidar_tracker', ()), ('lidar_looks', ('enable_lidar_tracker',))])
def test_a_thornbots_pkg_without_a_lidar_feature_fails(
        e2e, monkeypatch, tmp_path, name, declared, run_tests):
    installed_auto_launch(e2e, monkeypatch, tmp_path, *declared)
    with pytest.raises(RuntimeError, match=f'does not support {name}'):
        suite_command(e2e, run_tests=run_tests, **{name: 'true'})


def test_lidar_features_reach_the_stack_and_its_startup_barrier(e2e, monkeypatch, tmp_path):
    installed_auto_launch(e2e, monkeypatch, tmp_path, 'enable_lidar_tracker', 'lidar_looks')
    command = suite_command(e2e, lidar_looks='true')
    assert command[command.index('--stack-arg') + 1] == 'lidar_looks:=true'
    assert 'lidar_tracker' in e2e._barrier_nodes('mcb_match', lidar_tracker=True)
    assert 'lidar_tracker' not in e2e._barrier_nodes('mcb_match')


def test_the_startup_barrier_covers_the_nodes_that_start_and_answer_the_chains(e2e):
    assert {'clock_bridge', 'lockstep_coordinator'} <= set(e2e._barrier_nodes('mcb_parked'))
    marks = {'pose_consumed', 'scan_odom_gate'}
    assert marks <= set(e2e._barrier_nodes('mcb_parked', producers=True))
    assert not marks & set(e2e._barrier_nodes('mcb_parked'))


@pytest.mark.parametrize('name, value', [
    ('target_speed', '1.0'), ('target_spin_hz', '0.5'), ('harness_chain', 'true'),
    ('uart_baud', '921600'), ('uart_relay_fixture', 'true'), ('uart_deterministic', 'false'),
    ('epoch_coordinator_delay_s', '2')])
def test_arguments_the_suite_cannot_honour_are_refused(e2e, name, value):
    with pytest.raises(RuntimeError, match=name):
        suite_command(e2e, **{name: value})


def test_the_scan_chain_follows_the_lidar_the_model_defines(e2e):
    assert e2e.LIDAR_PERIOD_S == pytest.approx(1.0 / 11.2)
    chain = e2e.PRODUCER_CHAINS['scan']
    assert chain['period_s'] == e2e.LIDAR_PERIOD_S
    assert chain['follow_acks']


def test_the_nav2_planner_reaches_the_route_suite_only(e2e):
    command = suite_command(e2e, stage='mcb_route', nav_planner='nav2')
    assert command[command.index('--planner') + 1] == 'nav2'


@pytest.mark.parametrize('stage', ['mcb_parked', 'mcb_drive', 'mcb_match'])
@pytest.mark.parametrize('name, value', [('nav_planner', 'nav2'), ('route_team', 'red')])
def test_other_stages_refuse_the_route_arguments(e2e, stage, name, value):
    with pytest.raises(RuntimeError, match=name):
        suite_command(e2e, stage=stage, **{name: value})

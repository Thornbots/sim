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
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
import pytest


def _launch():
    path = Path(__file__).parents[1] / 'launch' / 'estimation.launch.py'
    spec = importlib.util.spec_from_file_location('estimation_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _context(module, **overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


def _bench_world(monkeypatch, **overrides):
    module = _launch()
    monkeypatch.setattr(module, '_require_aim_standin', lambda: None)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    actions = module._stack(_context(module, headless='true', run_tests='false', **overrides))
    return next(a['parameters'][0] for a in actions
                if isinstance(a, dict) and a['executable'] == 'bench_world')


def test_the_default_sends_the_nodes_normals(monkeypatch):
    assert _bench_world(monkeypatch)['normal_model'] == 'node'


@pytest.mark.parametrize('model', ['none', 'analytic', 'node'])
def test_each_normal_model_reaches_bench_world(monkeypatch, model):
    assert _bench_world(monkeypatch, normal_model=model)['normal_model'] == model


@pytest.mark.parametrize('model', ['pipeline', 'None', ''])
def test_an_unknown_normal_model_fails(model):
    with pytest.raises(RuntimeError, match='normal_model'):
        _context(_launch(), normal_model=model)


def test_the_old_switch_fails_instead_of_doing_nothing(monkeypatch):
    with pytest.raises(RuntimeError, match='normal_model:='):
        _bench_world(monkeypatch, emit_normal='true')


@pytest.mark.parametrize('model', ['none', 'node'])
def test_a_flip_probability_needs_the_analytic_model(monkeypatch, model):
    with pytest.raises(RuntimeError, match='normal_model:=analytic'):
        _bench_world(monkeypatch, normal_flip_probability='0.1', normal_model=model)


@pytest.mark.parametrize('args, expected', [
    ({}, '10,20,30'), ({'stationary_yaws': 'none'}, None), ({'stationary_yaws': ''}, None),
    ({'stationary_yaws': '15'}, '15')])
def test_turned_targets_run_by_default(monkeypatch, args, expected):
    module = _launch()
    monkeypatch.setattr(module, 'suite_command', lambda suite: [suite])
    context = _context(module, **args)
    cmd = [perform_substitutions(context, part) for part in module._tests(context)[0].cmd]
    got = cmd[cmd.index('--stationary-yaws') + 1] if '--stationary-yaws' in cmd else None
    assert got == expected


def _suite_command(monkeypatch, **args):
    module = _launch()
    monkeypatch.setattr(module, 'suite_command', lambda suite: [suite])
    context = _context(module, **args)
    return [perform_substitutions(context, part) for part in module._tests(context)[0].cmd]


def test_the_node_assumes_more_noise_than_the_bench_adds(monkeypatch):
    world = _bench_world(monkeypatch)
    assert (world['normal_keypoint_px_std'], world['normal_assumed_px_std']) == (
        1.0, _depth_node_config()['normal_yaw_px_std'])
    world = _bench_world(monkeypatch, normal_keypoint_px_std='3', normal_assumed_px_std='1.5')
    assert (world['normal_keypoint_px_std'], world['normal_assumed_px_std']) == (3.0, 1.5)


@pytest.mark.parametrize('args, measured', [
    ({}, True), ({'use_measured_normal': 'false'}, False), ({'normal_model': 'none'}, False)])
def test_cells_without_normals_are_named_apart(monkeypatch, args, measured):
    cmd = _suite_command(monkeypatch, **args)
    assert ('--no-measured-normals' not in cmd) == measured
    assert cmd[cmd.index('--normal-px') + 1] == '1.0'


@pytest.mark.parametrize('args, expected', [
    ({}, '2,3'), ({'noise_cells_px': 'none'}, None), ({'noise_cells_px': '1.5'}, '1.5')])
def test_noise_cells_run_by_default(monkeypatch, args, expected):
    cmd = _suite_command(monkeypatch, **args)
    assert (cmd[cmd.index('--noise-px') + 1] if '--noise-px' in cmd else None) == expected


def _depth_node_config():
    import yaml
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('roi_depth_query')) / 'config' / 'armor_geometry.yaml'
    return yaml.safe_load(path.read_text())['/**']['ros__parameters']


def test_the_panel_size_comes_from_the_depth_nodes_config(monkeypatch):
    params = _depth_node_config()
    world = _bench_world(monkeypatch)
    assert (world['normal_bar_spacing_m'], world['normal_bar_length_m']) == (
        params['plate.light_bar_spacing_m'], params['plate.light_bar_length_m'])
    world = _bench_world(monkeypatch, plate_bar_spacing_m='0.1', plate_bar_length_m='0.05')
    assert (world['normal_bar_spacing_m'], world['normal_bar_length_m']) == (0.1, 0.05)
    with pytest.raises(RuntimeError, match='both'):
        _bench_world(monkeypatch, plate_bar_spacing_m='0.1')


def test_the_real_panel_can_differ_from_the_one_the_node_assumes(monkeypatch):
    world = _bench_world(monkeypatch)
    assert (world['normal_real_bar_spacing_m'], world['normal_real_bar_length_m']) == (0.0, 0.0)
    world = _bench_world(monkeypatch, plate_real_bar_spacing_m='0.1309',
                         plate_real_bar_length_m='0.0596')
    assert (world['normal_real_bar_spacing_m'], world['normal_real_bar_length_m']) == (
        0.1309, 0.0596)
    with pytest.raises(RuntimeError, match='both'):
        _bench_world(monkeypatch, plate_real_bar_length_m='0.0596')


def test_detector_stats_reach_bench_world(monkeypatch):
    assert _bench_world(monkeypatch)['detector_stats'] == ''
    world = _bench_world(monkeypatch, detector_stats='yolo26s_26_midseason_v5',
                         detector_confidence='0.25')
    assert (world['detector_stats'], world['detector_confidence']) == (
        'yolo26s_26_midseason_v5', 0.25)

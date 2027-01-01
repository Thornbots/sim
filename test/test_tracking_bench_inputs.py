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


def test_the_default_sends_no_normals(monkeypatch):
    assert _bench_world(monkeypatch)['normal_model'] == 'none'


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


@pytest.mark.parametrize('yaws, expected', [('', None), ('10 20 30', '10,20,30')])
def test_turned_targets_are_opt_in(monkeypatch, yaws, expected):
    module = _launch()
    monkeypatch.setattr(module, 'suite_command', lambda suite: [suite])
    context = _context(module, **({'stationary_yaws': yaws} if yaws else {}))
    cmd = [perform_substitutions(context, part) for part in module._tests(context)[0].cmd]
    got = cmd[cmd.index('--stationary-yaws') + 1] if '--stationary-yaws' in cmd else None
    assert got == expected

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
import json
import os
from pathlib import Path
import re
import subprocess

COMMITTED = Path(__file__).parents[1] / 'include/sim/estimation_limits_data.hpp'


def cells(text):
    code = re.sub(r'\s+', '', re.sub(r'//.*', '', text))
    found = re.findall(r'\{"([^"]+)",\{((?:\{"\w+",[\d.]+\},?)*)\}\}', code)
    result = {name: dict(re.findall(r'"(\w+)",([\d.]+)', body)) for name, body in found}
    assert len(result) == len(found)
    return result


def run_names(text):
    comment = re.search(r'Runs:((?:.*\n//)*.*)', text)[1].replace('\n//', ' ')
    return [name.strip() for name in comment.split(',')]


def limits(tmp_path, keep, cell='new-cell'):
    run = tmp_path / 'run1'
    run.mkdir(exist_ok=True)
    (run / 'estimation.jsonl').write_text(
        json.dumps({'cell': cell, 'facing_panel_m': {'p95': 0.05}}) + '\n')
    return subprocess.run(
        [os.environ['SIM_ESTIMATION_LIMITS'], str(run), '--keep', str(keep)],
        capture_output=True, text=True, check=False, timeout=10)


def test_keep_preserves_every_committed_cell(tmp_path):
    committed = COMMITTED.read_text()
    before = cells(committed)
    assert len(before) == len(re.findall(r'"[^"]+",\s*\{\s*\{', committed))
    assert len(before) >= 72
    keep = COMMITTED
    for _ in range(2):
        result = limits(tmp_path, keep)
        assert result.returncode == 0, result.stderr
        after = cells(result.stdout)
        assert after.pop('new-cell') == {'facing_panel_m': '0.1000'}
        assert after == before
        assert run_names(result.stdout) == run_names(committed) + ['run1']
        assert '0.0822, 0.0729, 0.0747' in result.stdout
        keep = tmp_path / 'again.hpp'
        keep.write_text(result.stdout)


def test_a_rescored_cell_replaces_the_kept_one(tmp_path):
    name = 'flat-speed0.5-diagonal-shooter0'
    result = limits(tmp_path, COMMITTED, name)
    assert result.returncode == 0, result.stderr
    after = cells(result.stdout)
    assert after[name] == {'facing_panel_m': '0.1000'}
    assert len(after) == len(cells(COMMITTED.read_text()))


def test_keep_without_cells_fails(tmp_path):
    committed = COMMITTED.read_text()
    for text in ('', 'const std::map<int, int> LIMITS{};\n', committed[:len(committed) // 2]):
        keep = tmp_path / 'bad.hpp'
        keep.write_text(text)
        result = limits(tmp_path, keep)
        assert result.returncode == 1
        assert '--keep' in result.stderr
        assert not result.stdout

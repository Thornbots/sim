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
"""Exercise estimation_limits --keep on the committed header and its own output."""
import json
import os
from pathlib import Path
import re
import subprocess

COMMITTED = Path(__file__).parents[1] / 'include/sim/estimation_limits_data.hpp'


def cells(text):
    """Map each cell to its metrics, ignoring layout and comments."""
    code = re.sub(r'\s+', '', re.sub(r'//.*', '', text))
    found = re.findall(r'\{"([^"]+)",\{((?:\{"\w+",[\d.]+\},?)*)\}\}', code)
    result = {name: dict(re.findall(r'"(\w+)",([\d.]+)', body)) for name, body in found}
    assert len(result) == len(found)
    return result


def run_names(text):
    """List the header's runs, joining a wrapped comment."""
    comment = re.search(r'Runs:((?:.*\n//)*.*)', text)[1].replace('\n//', ' ')
    return [name.strip() for name in comment.split(',')]


def limits(tmp_path, keep, cell='new-cell'):
    """Score one cell in a new run and keep the rest of `keep`."""
    run = tmp_path / 'run1'
    run.mkdir(exist_ok=True)
    (run / 'estimation.jsonl').write_text(
        json.dumps({'cell': cell, 'facing_panel_m': {'p95': 0.05}}) + '\n')
    return subprocess.run(
        [os.environ['SIM_ESTIMATION_LIMITS'], str(run), '--keep', str(keep)],
        capture_output=True, text=True, check=False, timeout=10)


def test_keep_preserves_every_committed_cell(tmp_path):
    """The reformatted committed header and the tool's own layout both survive."""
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
        # Per-run values live in the comments.
        assert '0.0822, 0.0729, 0.0747' in result.stdout
        keep = tmp_path / 'again.hpp'
        keep.write_text(result.stdout)


def test_a_rescored_cell_replaces_the_kept_one(tmp_path):
    """New runs win over the kept header for their own cells only."""
    name = 'flat-speed0.5-diagonal-shooter0'
    result = limits(tmp_path, COMMITTED, name)
    assert result.returncode == 0, result.stderr
    after = cells(result.stdout)
    assert after[name] == {'facing_panel_m': '0.1000'}
    assert len(after) == len(cells(COMMITTED.read_text()))


def test_keep_without_cells_fails(tmp_path):
    """An empty, truncated or foreign file must not turn the limits off."""
    committed = COMMITTED.read_text()
    for text in ('', 'const std::map<int, int> LIMITS{};\n', committed[:len(committed) // 2]):
        keep = tmp_path / 'bad.hpp'
        keep.write_text(text)
        result = limits(tmp_path, keep)
        assert result.returncode == 1
        assert '--keep' in result.stderr
        assert not result.stdout

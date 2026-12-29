# T23 lidar comparison

Scripts for the runs still missing from sim #197 and thornbots_pkg #134 and #135.
This branch is not meant to be merged, and nothing here starts by itself.

To run it on GitHub, copy `cloud-t23.yml` to `.github/workflows/` on a branch named
`cloud/t23-lidar` and push. It runs at most four jobs at once. Delete that branch after.
First update the `new` commits in it if the PRs have moved.

| Jobs | Compare | Question |
| --- | --- | --- |
| `match-old-N`, `match-new-N` | same seed, 2-6 | Do visible robots hurt localization or matches? |
| `match-new-N`, `match-looks-N` | same seed, 2-6 | Does `lidar_looks` hurt matches? |
| `drift-old-N`, `drift-new-N` | pairs | Do the drift scenarios regress? |
| `drive-old-1`, `drive-looks-1` | pair | Does driving regress with looks on? |

`old` is nightly before the PRs. Compare only runs from the same kind of machine and
report the real-time factor. Seed 6 failed on old and new code alike before the rebase.

Each job uploads `evidence/`: `run/summary.json` holds the verdict and localization error,
`tracks.jsonl` the lidar tracks beside the true positions. `summarize_tracks.py` reads the
match folders. `looks_bench.py` is the time-to-first-detection bench
(`ARGS="looks <true|false> 0.5"`), and `summarize_looks.py` reads its output.

## On one machine

`local.sh` runs the same jobs in agent containers. Run it from outside the trees it makes:

```bash
T23_NIGHTLY=SHA local.sh prepare DIR   # DIR/{old,new,looks}: workspace clones at SHA
local.sh build DIR VARIANT      # container t23-VARIANT, firmware and colcon build
local.sh defaults DIR VARIANT   # old and new must write the same points.txt
local.sh pkgtest DIR VARIANT        # colcon test for thornbots_pkg and sim
local.sh jobs DIR VARIANT lockstep|drift   # results in DIR/evidence/JOB, exit codes in rc.txt
local.sh down DIR               # remove the containers; the trees stay
```

The three variants can build and run their `lockstep` jobs at the same time. Run `drift`
for `old` and `new` together on an otherwise quiet machine: it runs on wall time.

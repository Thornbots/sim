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

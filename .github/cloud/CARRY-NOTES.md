# Board-backend localization divergence during the between-games carry (unfinished)

Never merge this branch. It adds `--carry-only` and extra trace fields to `route_suite`.

## Repeat
Push a commit to this branch without `[skip ci]`: `.github/workflows/cloud-route.yml` runs the
carry case on Renode and hosted and uploads `route_trace.jsonl` and `stack.log` per cell.
Locally, in a built workspace:

    tools/run_suite.sh mcb_route route_team:=blue backend:=renode headless:=true \\
      log_dir:=<dir> pytest_args:="--chassis-power 80 --carry-only"

Read the trace with `python3 -I .github/cloud/probe.py <dir>/route_trace.jsonl`.
`jump.py TRACE T0 T1 STEP` prints samples; `carry.py` and `renode.py` summarise full runs.
The workflow builds against thornbots_workspace ccb3b672 with this sim checkout.

## State
Run 52224015885 was cancelled at 15.5 s of simulated time, before the carry, so it gave
no cause. Hosted carry-only run 52224463874 passed. See the GitHub issue for the findings.

## Heading hypothesis (2026-12-29, untested)
`push_home` sets the chassis to the spawn heading at every step. The board's IMU yaw only
integrates the gyro, which `set_pose` doesn't move, so that turn stays as a heading error. The
hosted backend is given the true yaw. In run 52194206093 the board robot had settled 15.5 deg
off the spawn heading, and `map->root` error rose from the first carry step.

`head_yaw_error` in the trace is the MCB's reported head yaw minus truth. Compare:

    pytest_args:="--chassis-power 80 --carry-only"                    # spawn heading, as before
    pytest_args:="--chassis-power 80 --carry-only --carry-settled"    # keeps the settled heading

It's confirmed if the first gives a head yaw error equal to the snap and diverges, and the
second gives neither. `heading.py TRACE` prints the error through the carry.

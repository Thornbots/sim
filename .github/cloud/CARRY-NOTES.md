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

## Heading experiments (2026-12-29, MCBV3 da46a38c, blue, 80 W, carry-only)
`push_home` rewrites the robot's pose every 50 ms. The board's attitude only integrates its gyro
(main.cpp sets both Mahony gains to 0), which `set_pose` doesn't move. Hosted gets the true yaw.

- Board, spawn heading: the first step turned the chassis 193.86 deg and the head yaw error went
  from 0 to 166.14 deg, the same angle. map->root error passed 9 m.
- Board, `--carry-settled`: no jump, but the error still grew from 0 to 60 deg by x 4 at a
  constant chassis heading, and map->root error reached 3.0 m. So the yaw snap isn't all of it.
  A first try died at 19.6 s, before the carry: the board process stopped answering.
- Next, `--carry-full`: also keeps the settled height, roll and pitch. Hypothesis: each step
  zeroes a small tilt the gyro did measure, so the board's tilt estimate builds up. `z`, `roll`
  and `pitch` in the trace are truth.

`head_yaw_error` is the MCB's reported head yaw minus truth; `heading.py TRACE` prints it.

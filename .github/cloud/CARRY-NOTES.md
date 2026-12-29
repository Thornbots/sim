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

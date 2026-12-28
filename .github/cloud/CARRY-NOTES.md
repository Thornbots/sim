# UNFINISHED: Renode failure in game 2 of mcb_route (paused 2026-12-28)

## Known
- Run 52194206093 (pre-rebase code): game 1 passed on Renode. Game 2 failed after the
  carry between games, and the job was cut off at 240 minutes.
- `map->root` error rose from 3 cm (x 3.5) to 19 cm (x 4.1) during the carry, before the
  first RELOCALIZE step and before any yaw wobble.
- `mcb_relay` then walked its offset after localization in steps of about 0.3 m
  (`max_step_m`). `/mcb/navigation_odom` is raw odometry plus that offset.
- From x 4.2 the carried chassis stopped following `set_pose` cleanly (yaw 1.47 to 1.67 rad).

## Ruled out
- Raw odometry or pod drift starting it: the estimate stayed within 4 cm until the first step.
- The same carry on hosted: `map->root` error at most 6.5 cm in six full runs.
  Carry-only hosted run 52224463874 passed, with a 0.31 m transient at the first carry
  sample (the harness snaps yaw to spawn heading) that recovered within 5 s.

## Not known
- Why localization diverges on Renode. Harness or firmware is undecided, so treat a real
  robot as possibly affected.

## Next
1. Read carry-renode from run 52224015885 (artifact `carry-renode`) with
   `python3 -I analysis/probe.py route_trace.jsonl`, against run 52224463874.
   Check `map_odom` against truth, the head joint, motor effort and RELOCALIZE order.
2. If it reproduces: repeat with the yaw snap removed (carry at the settled yaw), then with
   RELOCALIZE withheld during the carry.

## ROBOT_TESTS draft
**Carry between games without a restart (sentry).** After a match, carry the robot from the
pipes point back to the Starting Zone without restarting. Record `/localization/map_odom`,
`/odom`, `/mcb/navigation_odom`, `/dji_serial_bridge/relocalize`, `/scan` and `/joint_states`.
Pass: `/mcb/navigation_odom` is within 0.3 m of the taped start before the next game, and
the route then runs. Until this passes, restart the stack between games at the Starting Zone
and check the position in Foxglove before the countdown.

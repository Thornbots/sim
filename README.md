# sim

Integration tests for the sentry: a `gz sim` model of the ARCC Season 2 3v3 field running the real
`thornbots_pkg` stack and the real MCB firmware behind a real UART, plus two CV benches without gz.

## Run the tests

### Build

```bash
sudo src/isaac_ros_common/docker/scripts/install-sim.sh      # once per fresh container
colcon build --symlink-install --packages-select sim
source /workspaces/isaac_ros-dev/install/setup.bash
```

Keep `--symlink-install`, or edits do nothing until a rebuild. MCB stages need firmware: hosted
(`tools/build_mcb_firmware.sh`, after initialising `firmware/MCBV3`) or, the default, the board ELF
in Renode (`tools/install_renode.sh`, `scons build robot=sentry profile=release`, then build `sim`
with `-DSIM_RENODE_ROOT=<dir>`; needs `binutils-arm-none-eabi`). Rebuild after firmware edits. The
CV benches need the `firmware/MCBV3` checkout at build time.

### Launch sim by hand

`ros2 launch sim sim.launch.py` (`--show-args` lists the options). `mcb.launch.py` adds the firmware
and bridge without an opponent.

### Suites

Run one suite at a time, alone in a fresh ROS domain, through the wrapper:

```bash
src/sim/tools/run_suite.sh <suite> [launch args]     # log_dir:=<fresh dir>
```

| Suite | Scores |
| --- | --- |
| `localization_drift` | localization against injected odometry noise, slip, jerks and obstacles |
| `ekf` | EKF against raw `/odom`; run after `ekf.yaml` or rf2o changes |
| `aim` | firmware aim planner against a perfectly known target (no gz) |
| `tracking` | tracker against noisy detections (no gz) |
| `mcb_parked` | firmware ingress, then hits on a moving target while parked |
| `mcb_drive` | driving to centre while shooting (diagnostic tier) |
| `mcb_match` | 2v2 centre fight with HP (diagnostic tier) |
| `mcb_route` | nav_pkg's route over two games |

MCB stages default to `backend:=renode`; `backend:=hosted` is the faster fixture. The last line is
`PASS|FAIL <suite> <summary.json>`. Not in the wrapper: `ros2 run sim lockstep_suite`, `mcb_physics_suite`, and
`tools/lifecycle_check.sh` (shutdown acceptance). `colcon test --packages-select sim` also starts gz,
so stop other stacks first.

### Record a suite video

```sh
python3 src/sim/tools/record_e2e.py capture <suite> <fresh take dir>
python3 src/sim/tools/record_e2e.py render <take dir> <out>.mp4 --pr-clip
```

Render requires a PASS summary.

#### Follow camera

`src/gui/FollowCamera.cpp`, a gz GUI plugin in `rviz/*-gz.config`, frames our robot and the nearest
target once `/gui/follow_camera` enables it. Its settings are plugin elements.

## Reading results

### What makes a run invalid

- The native log checker (`check_bench_log`, run by the wrapper) did not accept it. A GTest pass or
  launch exit status alone is not enough.
- Any lockstep timeout, a stalled clock, or a nonzero `latest_tf_fallbacks` count in a lockstep stage.
- Another stack ran beside it: ROS topics are shared machine-wide.
- It passed only after rerunning until green or loosening a limit. Judge accuracy changes on three
  repeats.
- On the CV benches, `real_time_factor` above 0: those runs don't repeat.

### Floors and limits

Never loosen these to pass.

- `aim`: per-cell `FLOORS` in `include/sim/shot_floors_data.hpp` (lowest of three runs minus 10
  points, from `ros2 run sim shot_floors`). Cells without a floor use placeholders and say so.
- `tracking`: `LIMITS` in `include/sim/estimation_limits_data.hpp` (from `estimation_limits`). A cell
  without limits passes on liveness only, as the `-px3` noise cells do. The bench runs the tracker with
  plate normals; still targets turned 20 and 30° are limited tightly enough that a tracker ignoring them
  fails, except with the shooter moving. At 45° most are; at 10° normals carry no yaw. `use_measured_normal:=false` runs the
  tracker without normals, the robot's fallback, in `-nonormals` cells with their own limits and the same
  noise draws. Run both.
- `localization_drift`: bounds in `include/sim/drift_score.hpp` and
  `test/localization/localization_suite.cpp`. `odom_stuck` checks liveness only, not recovered
  localization. Thresholds are unvalidated at a `speed:=` other than 4.0.
- `mcb_parked`: hit floors and localization and parking bounds in `test/e2e/e2e_suite.cpp`. `mcb_drive` and
  `mcb_match` have no combat floors: a pass means the stack stayed live, not that it shoots well.

### Known random failures

- `ekf` fails about one run in eight from the emulator's parked noise; record it against
  [sim #211](https://github.com/Thornbots/sim/issues/211).
- `jerk_with_motion`'s largest shoves end close to its 0.4 m limit
  ([sim #201](https://github.com/Thornbots/sim/issues/201)).

## Design

### The world frame

The gz world is the field frame (REP 105, origin at field centre, x toward blue).
`world/model.config` picks the default field. Both teams boot facing +y at the Starting Zone centres
(`sim/field.py`). Raw MCB POSE starts at (0, 0) at boot; aiming uses raw `odom`.

### Team look

`team:=red|blue` and `role:=sentry|standard` dress `sentry_v2` like ARCC robots (2027 LED panel
faces, HP light bar); all are visual only. Detections come from panel poses, never from these faces.

### MCB aim stand-in

The benches compile the firmware's own `AimPlanner.cpp` into `mcb_aim_standin`; there is no copy in
sim.

### MCB emulator

The referee sends the chassis power limit (`/mcb_emulator` `chassis_power_limit`, 80 W for 3v3; set
120 for the Sentry Tournament) and the launcher heat limits; an exit during a heat lock fails the E2E
suite. See the [game context](../docs/ARCC_2026_SENTRY_CONTEXT.md#sentry-limits-autonomy-and-combat-3v3).

#### Type C board execution with Renode

The board ELF runs in Renode 1.17.0 inside each 1 ms gz step. It boots for about 100 s, and a full
MCB suite takes about 12 min. Install Renode outside `/tmp/renode-*`.

#### Combat visuals

With a gz window, launcher exits draw balls and credited hits blink the panel
(`projectile_balls:=false`, `armor_hit_blinks:=false`).

## Model limits

- Default detections are truth stand-ins: no YOLO, camera or occlusion. For rendered images with the real
  model on the CPU, run `scripts/image_bench_deps.sh`, then `tools/run_suite.sh tracking cv_source:=images
  model_onnx:=<absolute path>`; it doesn't measure robot latency. They use a 640x480 image; the robot
  streams 960x540. The analytic normal noise uses the 640x480 focal length.
- `detector_stats:=<name or path>` makes the stand-ins imitate a model's measured scores without running
  it: missed panels and misread numbers by distance, corner error, and false detections. It works in
  `tracking` and the `mcb_*` suites (in `sim.launch.py`, the arguments are
  `cv_detector_stats` and `cv_detector_confidence`). Names are files in `detectors/`; for another model, pass the JSON from model-training's `score_v6.py set --json`.
  `detector_confidence` picks the threshold. It replaces the dropout and, in `tracking`, the corner
  noise; camera noise stays as set. The suites' limits were measured without it. Each frame is drawn on
  its own, so it can't show a panel staying missed for many frames, and blur, lighting and view angle
  have no effect.
- The tracking bench's plate normals come from `roi_depth_node`'s solver, for the panel in its
  `armor_geometry.yaml` (`plate_bar_spacing_m`, `plate_bar_length_m` override it), and the node's yaw
  std assumes its `normal_yaw_px_std` (`normal_assumed_px_std` overrides it). Corners get 1 px of noise
  (`normal_keypoint_px_std`); the `-px2` and `-px3` cells use 2 and 3 px. The real noise and panel size
  are unmeasured. `plate_real_bar_spacing_m` and `plate_real_bar_length_m` draw a panel of another size
  than the node assumes.
- D435 noise, dropout, latency and `yaw_bearing_damping` are estimates, not measurements.
- Hosted firmware timing is not board timing. Renode is not cycle-accurate.
- The motor plant (traction, inertia, gearbox, indexer) is estimated, and its current drive is
  quasistatic. Board gimbal timing is uncalibrated.
- No air drag, appendage blockers, ghost heat, ammo or respawn; no chassis power draw.
- The lidar captures all rays at once, with constant noise and no material dropout.
- The aiming bench uses straight rays and a perfect gimbal.

## Constraints

- Keep the gz physics step at 1 ms; 2-4 ms destabilised the head PID.
- `src/bench_world.cpp` has its own copy of the lockstep and emulator logic; change both.
- `camera_container` keeps the depth bridge and its consumers in one process; frames drop over UDP.
- Keep RViz topics at queue depth 1: it reads one message per frame, so deeper queues show old data.
- `kCenter` in `match_scenario.cpp` is a fixture point, not a navigation target.
- `estimation.launch.py`: keep the tracker's `pose_latency_s: 0`; don't raise `pace_slack_s` to 0.02.
- `lidar_scan`'s `noise_stddev_m`, not gz noise, keeps runs repeatable.
- Lockstep stages read TF 0.05 s before the tick; 0.1 s breaks the parked p95 bound.
- Keep the lidar's symmetric ±π endpoints; rf2o refuses a 0-2π grid.
- Keep approach firing off until every route reaches centre. Never add an old UART-format fallback.

## Licence

[GPL 3.0](LICENSE) or later. `renode/TypeCI2C.cs` is under [MIT](renode/licenses/MIT.txt).

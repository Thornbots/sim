# Changelog

## Unreleased

- Fix the lockstep startup stall that ended about 1 run in 100 with "no ack ... producer stuck" on
  a different topic each time ([#220](https://github.com/Thornbots/sim/issues/220)). Starting the
  whole stack at once overflows the DDS discovery sockets, so some publishers learned of a reader
  only seconds later, after the world had been released, and their first message was lost.
  `startup_barrier` now waits until those sockets have gone 4.5 s without dropping a packet,
  and the E2E harness gets a clock value sent before it joined. A start takes about 3 s longer.
- Fix the lockstep startup stall that ended a run after about 70 s with "no ack on
  /scan_odom/quality /map_pose_publisher/scan_seen". gz's lidar scanned a step early when the
  ROS bridge subscribed too late, and the coordinator ignored that scan and kept waiting. The
  gate now subscribes first and holds the world at zero until the lidar's first scan. A scan
  stamped too early also fails the run at once, with its stamp.
- Score Sentry shots at 23 m/s, 0.024 rad below the bore, as the firmware now aims (was
  22 m/s and 0.042 rad). A test keeps the scorer's launch bias equal to the firmware's.
- The tracking bench can send plate normals as `roi_depth_node` would, from that node's own
  solver on noisy keypoints, withheld when it can't resolve the flip: `normal_model:=node`.
  **The default is still no normals, so a passing default run says nothing about how the tracker
  uses them.** With `node`, six head-on still cells miss their yaw limit
  ([Realsense_ROI_Depth_Rectifier#37](https://github.com/Thornbots/Realsense_ROI_Depth_Rectifier/issues/37)).
  `normal_model:=analytic` replaces `emit_normal:=true`, and passing `emit_normal` is now an error.
  `sim` now builds against OpenCV when `Realsense_ROI_Depth_Rectifier` is checked out.
- `stationary_yaws:='10 20 30'` adds still targets turned that far to the tracking bench. They're
  measurements only: off by default and never held to a limit.
- The tracking bench's still staggered cell on the lateral path starts at y = -2.4 m again, where
  its limits were recorded. Since each case began restarting its target it had sat at y = 0, with
  one panel in view.
- The drift suite caps the sim at 2x real time by default. Uncapped, a fast machine ran it
  at 3.8x, where `jerk_with_motion`'s typical error doubled, and all 5 runs failed once a bag
  recorder shared the machine. Pass `real_time_factor:=0` for the old behaviour; the ekf suite
  still runs uncapped
  ([#212](https://github.com/Thornbots/sim/issues/212)).
- Add moving-shooter cells to `shot_hit_suite` (strafe at 0.5, 1, and 2 m/s, moving
  target while strafing, radial at 1 m/s, spinning chassis at 1.5 Hz, and
  `shooter_vel_lead` on vs off), and rotate `point_shooter`'s `RobotPose`
  velocity from `root` to `odom`.
- `jerk_with_motion` drives to the loop's fixed corners. It computed each target from a truth
  sample that usually predated the jerk, so the robot ended up to 0.5 m outside the loop and
  leaned on the Central Wall ([#201](https://github.com/Thornbots/sim/issues/201)). Limits, trial
  count and jerk sizes are unchanged. The drift suite now logs chassis tilt and wall gap.
- Refuse a CV bench speed that does not print exactly in its cell name
  (`speeds:=4.0000001` ran as `speed4` against speed 4's limits). Tests check
  that the cell filters only select cells; the default sweep is unchanged.
- Make `sim_clock` wait for a slow shot bench scorer, so a busy machine can't cost a cell
  its samples. One scorer node now serves the whole suite, so the clock holds between cells,
  for up to 30 s. A shot also waits for the aim at its exit; a scorer up to 25 ms behind
  fired along a stale one and missed at 4 m/s. Cells report lost truth samples. See
  [scoring bench](README.md#run-the-tests).
- Score the estimation bench at `real_time_factor:=1`. `bench_world` honoured the
  `/bench/pacing` hold only in lockstep, so at a fixed rate every cell failed with
  `bench_world failed to hold` after 60 s.
- `sim.launch.py` and the localization and e2e suites ignore an inherited `ROS_LOCALHOST_ONLY`;
  `estimation.launch.py` and `shot_hit.launch.py` don't do so themselves. With `remote_dds` on,
  setting it no longer keeps traffic on the machine. With it set to 1, rcl put shared memory
  back on the nodes pinned to UDP. We don't know that this caused the 2 of 190 stack startups
  that timed out: neither side failed when we tried it again
  ([#201](https://github.com/Thornbots/sim/issues/201)).
- `build_mcb_firmware.sh` checks for `jinja2` before it builds and names the
  package to install. Without it the build stopped partway with a traceback.
- Add the `mcb_route` stage: the firmware drives `nav_pkg`'s current route from
  either team's start over two games, with HP retreats, and fails within
  10 mm of the field. See [field route](README.md#field-route-mcb_route).
- Add the opt-in drift scenario `reboot_while_driving`: the emulated MCB goes silent for
  0.3 s, then 1 s, at 2 m/s and restarts odometry at zero. It scores rf2o's displacement
  against truth.
- `mcb_route` takes `nav_planner:=nav2` to drive Nav2's plans. It checks every goal against
  the logged plans, and ends by killing the planner: the robot must stop. A new test fails
  when the field mesh no longer gives `sentry_localization`'s planning maps.
- The other `mcb_*` stages refuse `route_team:=` and `nav_planner:=` instead of ignoring them.
- Run the lockstep `mcb_*` stages with either gz lidar timing. `gz-sensors-vendor` 0.0.8
  stamps scans at the true 1/11.2 s period; `scan_odom_gate` and the `scan` chain expected
  a fixed 89 ms grid and stalled at 0.408 s. Both now follow the scan stamps at the URDF's
  rate, and a lost scan fails the run. See [scan schedule](README.md#lidar-scan-schedule).
- The simulated lidar sees opponents and allies. Every robot was hidden from it,
  so localization never met the moving returns a match has. Our own model stays
  hidden from its own lidar. E2E stages take `enable_lidar_tracker` and
  `lidar_looks`, both off by default.
  See [which robots the lidar sees](README.md#which-robots-the-lidar-sees).
- Show every timed phase in the `suite timing` table. E2E's `ingress` had no
  column, and its time was counted twice in the total and the RTF because it
  runs inside bring-up.
- Launch every `gz_bridge` with `use_sim_time` off. The bridges never read the
  ROS clock, but each one received the 1 kHz `/clock`. `pose_consumed` also
  answers as soon as its inputs arrive, not on its next 1 ms poll. Both cut the
  time Gazebo waits in the lockstep `mcb_*` stages.
- The simulated referee sends the sentry an 80 W chassis power limit, the ARCC
  Season 2 3v3 value, instead of 240 W. The `chassis_power_limit` parameter of
  `/mcb_emulator` sets 120 W for the Sentry Tournament.
- `mcb_chicken_suite` asserts that sentry chicken mode holds the barrel within
  1.2° of its world pitch on a ±4° chassis tilt. It asserted that the barrel
  followed the chassis while chicken mode was off. Needs firmware with MCBV3 #179.
- Stop `mcb_drive` dropping launcher exits it cannot score yet. The scorer
  retries them, and the run fails if the drive's scored shots do not equal its
  launcher exits. The drive drain is now 1 s, as for parked cells.

- Stop an estimation bench interrupted while it starts from hanging or orphaning its
  nodes. Python's `KeyboardInterrupt` killed the launch task starting them, so the
  bench needed SIGKILL in 25 of 200 early interrupts; now 0 of 200.
- Pass `extrinsics.translation` to `roi_depth_node` in the image bench
  (`estimation.launch.py cv_source:=images`). The node now requires it, so the
  bench had stopped at its first frame. A test that needs no ONNX model checks
  that the node answers a frame with the bench's parameters.
- Pass `firmware_binary`, `foxglove`, `referee_hud`, `mcb_device_link`,
  `producer_chains` and `epoch_startup_timeout_s` to the stack an E2E suite
  launches. They were dropped, so a suite scored the default firmware under the
  requested ELF's name. Arguments the suite cannot honour, such as
  `target_speed`, now fail the launch. `lifecycle_check.sh` no longer names the
  hosted ELF for `BACKEND=renode`.
- Stop `ros2 run` behind an `env NAME=value` prefix with a group SIGINT in
  `sim::LaunchTree`. It matched only a bare `ros2 run`, so `test_mcb_bridge_pty`
  waited out two 15 s timeouts and SIGKILLed the bridge (32 s to 2 s). The debug
  bag and opponent startup tests also drop fixed waits.
- Keep every cell of the committed header in `estimation_limits --keep`. It
  matched only its own line layout, so it silently dropped all 72 cells of the
  reformatted header. It now fails when a `--keep` file has no cells.
- Give all four `mcb_match` robots the sentry model, matte team colours,
  armor light strips and role stickers, and a rear chassis Light Indicator.
  Gazebo shows a role badge and live referee HP above each robot
  (`referee_hud:=false` hides the overlay). The chassis lights go dark
  at zero HP. See [team look](README.md#team-look).
- Launch the firmware `run_mcb_firmware.sh` has just built. It built the hosted
  ELF from the worktree, then launched the Renode backend or the container
  workspace's older build. `backend:=renode` now needs `firmware_binary:=`.
- Report "MCB firmware exited (code)" when the firmware has died between ticks.
  The next tick's write raised SIGPIPE, which killed the Gazebo server with no
  message.
- Make same-seed estimation runs byte-identical, also under host load.
  `bench_world` holds at each pacing handoff where the scorer's last progress
  allows (`start_paused:=true` from the suite). Each step it sends
  `mcb_aim_standin` its own clock first and waits for its tick, then waits for
  `target_manager`'s `tick_ack_topic` and, after each pose, for `/tf` on
  `tf_ack_frames`. The tracker uses `tf_lookahead_s:=0.001`. The scorer takes
  arrival age and the viewer position from stamps, not callback time, and
  filters scored states on the logged precision.
- Discard and count board UART bytes when the Jetson PTY is full, as the hosted
  firmware does. `mcb_type_c` treated it as fatal, so a stopped UART bridge
  ended uncoordinated Renode runs (`mcb.launch.py`) within seconds.
- Score AMCL drift scenarios on `map->root` error against ground truth, and
  take liveness from the backend's own pose. `noise_correction` and the
  cornering scenarios judged only how far the correction moved, so a stalled
  AMCL scored perfectly. `jerk_with_motion` passed any correction of at most
  0.4 m, including none; it now needs the pose within 0.7x the jerk of truth.
- Wait up to 120 s, not 10 s, for Renode's control server: a loaded host timed
  out `mcb_match` bring-up.
- Deliver each lockstep scan and the clock sample at a hold to readers that
  discovery matched late or that a CPU stall delayed. Producer-chain stages
  latch `/scan` and read it reliably in rf2o, AMCL and `map_pose_publisher`,
  and robot clock readers become transient-local. A dropped scan or missed
  clock sample had held `mcb_match` forever under load.
- Refuse MCB referee parameters the wire cannot carry (`current_hp` -1,
  `game_stage` 16), with the allowed range as the reason. They were accepted and
  then ended Gazebo at the next referee frame; `game_type` above 15 changed the
  stage.
- `cv_target_emulator` skips target samples older than its odometry or joint
  history. It placed them with the oldest pose it had, which put the first frame
  up to centimetres off and failed `test_cv_target_emulator` at random.
- Fail `mcb_parked`'s disappearance cell when firing goes on more than 0.80 s
  after the target is hidden, or never started. The hidden target stays in
  place, so a robot that kept firing scored a high hit rate and passed.
- `pose_consumed` names the input or TF that still holds a POSE after 5 s.
- Release the boot hold only once the EKF answers a parameter request. It was
  released when the EKF's output appeared, which is before the EKF creates its
  tick timer. On a loaded host the clock could move in between, so the first
  tick never came and the run failed with `lockstep timeout: ekf at 0.035 s`.
- Let `OpponentMover`'s path callback outlive it. gz-transport can still be
  running a callback when its node is destroyed, so a path arriving as Gazebo
  stopped used freed samples and could crash the server.
- Give a bench or `mcb_parked` cell the same target spin whatever `speeds:=`
  selects. Spin came from the requested sweep's bounds, so `speeds:='0.5 1'`
  ran speed 1 at 1.00 Hz against limits recorded at 1.86 Hz. Default sweeps are
  unchanged. `estimation.jsonl` records `spin_hz`.
- Hold AMCL to lockstep in every producer-chain E2E stage. AMCL answers every
  scan, `map_pose_publisher` uses an answer only 50 ms after its scan and waits
  for it, and AMCL starts from the spawn prior at 5 s with `amcl_seed`. AMCL's
  compute time, wall-timed `/initialpose` retries and time-seeded draws had
  chosen RELOCALIZE, and with it the `mcb_match` route and drive-phase hit rate,
  by host CPU.
- Fail a lockstep run when `OpponentMover`'s path sample or `match_environment`'s
  Gazebo truth or odometry never arrives. After 5 s of wall time they had
  continued on older or partial data with no timeout reported. They now wait for
  the coordinator's 60 s guard and then stop the session.
- Record the Gazebo pane with a follow camera: the `FollowCamera` gz GUI plugin
  frames our robot and the nearest opponent at native resolution, smoothed in
  sim time, so MCB and localization videos need no digital zoom.
  `record_e2e.py capture --camera preset` keeps the fixed view.
- Compare the drift suite's `backend:=none` with truth in field coordinates. It
  subtracted the spawn from truth only, so every truth error was 1.84 m too
  large: four cornering scenarios always failed, and `noise_correction` could
  not. Scenarios now fail at once if the estimate does not start on truth.
- Shift `pose_emulator`'s odometry for `~/trigger_jerk` only if Gazebo confirms
  the teleport, and only from the first sample after it. A refused teleport had
  stepped odometry and still answered success, and queued samples from before a
  good one jumped by the jerk. The jerk scenario fails a trial that did not move.
- Recolor the localization RViz trails with Okabe-Ito colours and nested
  widths, mark the robot with a white disc and heading arrow, and dim lidar.
- Interpolate our chassis heading at the target stamp in `cv_target_emulator`.
  It took the nearest 100 Hz sample, which moved detections by up to 11 cm at 3 m
  while the chassis spun at 3π rad/s. Only interactive `spawn_target:=true` runs
  use this node.
- Keep every scenario's log with `restart_sim:=true` (`stack_N.log`). Each stack
  overwrote `stack.log`, so an unclean teardown in any scenario but the last
  was reported as a clean PASS.
- Reject `compare_runs` comparisons with no shared records, malformed trace
  objects or missing object fields. Keep optional outputs optional and report
  which absent/empty files were not compared; require finite numeric tolerance.

- Stop tracking colcon `build/`, `install/` and `log/` output from a 2026-10-02
  test run, and ignore those directories at the package root.
- Give `mcb_aim_standin` the sentry's chase jump hold (10 mm, 60 ms), so the
  no-MCB aim bench withholds the shots the firmware withholds. It used planner
  defaults, which leave the hold off. A test compares the tuning with the
  firmware source.
- Diagnose low-hit E2E segments from fields the scorer writes: the match
  breakdown's tracker error and the hosted gimbal's error off its setpoint. It
  read two fields nothing wrote, so only head TF or no shots could be named.
  `unmeasured_hops` lists hops without data, such as the gimbal under Renode.
- Publish one run summary for every guarded integration suite. Use its verdict
  for the runner exit status and the recording banner.
- Run the gz server as sim's `gz_server`, which takes SIGINT/SIGTERM off gz's
  asynchronous signal handler. Under `gz sim -s` the server could deadlock at
  shutdown and need SIGKILL, failing an otherwise passing run.
- Show the map, lidar and color-coded pose trails alongside the Gazebo
  driving area in the localization drift and EKF suites and their videos.
- Spawn the robot on the blue start pad of the selected world. With
  `world:=…/Spooky_Scrim_2v2.sdf` it appeared at the Season 2 start, 0.96 m
  outside that field.
- Show fading hit and miss traces in the aim bench's RViz view.
- Fail parked bench cells if a launcher exit in the scoring window goes unscored.
- Launch scored Sentry shots 0.042 rad below the bore, the robot-fitted
  `SHOT_PITCH_DOWN_BIAS` the firmware already aims against. Sim shots had flown
  that far high (about 7 cm at 1.6 m), putting spin-phase shots over the top edge.
- Correct five README statements: the `long_park_patrol` command, the camera's
  side of the muzzle (left, not right), the E2E stall limit (90 s), that the
  MCB does not gate fire on detection age, and Foxglove's default in
  `mcb.launch.py`.
- Shrink ghost hulls to 0.65 so no hull part hides a ghost's armor (E27 R42).
  At 0.75 the hull covered half of `armor_0`, turning face-on hits into hull
  contacts once per ghost revolution.

- Stage ghost ingress and give the Sentry a measured parked interval in
  `mcb_match`. Fail the scenario if drive, parked or spin has zero accuracy
  attempts, and log the detections published during the match.
- Darken defeated robots' armor, suppress their truth detections, and exempt
  friendly contacts from damage in `mcb_match`. Report referee credits and
  geometric accuracy separately.
- Let `LockstepGate`'s release callback outlive it, as `OpponentMover`'s path
  callback now does. A release arriving as Gazebo stopped could use a freed
  mutex and crash the server.
- Apply sentry referee heat to both firmware backends and enforce the launcher
  lock at physical projectile exit.
- Score cold aim bench cases against the firmware's chosen mode, the sentry
  heat budget and its 10 Hz launcher limit.
- Wait for matched DDS links before starting the paced aim bench clock.
- Scale the tracking bench truth watchdog with the configured simulation pace and
  fail the current test cell when a required truth sample never arrives.

- Share firmware's π/2 rad/s shot-gating cutout in the aim stand-in, with
  threshold/refresh parity coverage and an explicit chase comparison override.

- Score `mcb_parked` through tracker, target manager and bridge, accepting
  input-frame acknowledgements after bridge queue handoff in lockstep. Add a capture-time detection
  disappearance cell and record first-shot latency and post-disappearance
  physical-shot counts alongside shot/state scores. Existing scoring and
  chassis-settle criteria are unchanged.

- Route truth-state and tracking fixtures through the Jetson target manager.
  Estimation scoring retains every raw estimate; clock pacing acknowledges every
  consumed input even when a managed send is suppressed. Deterministic E2E
  startup also waits for the manager's epoch-zero timer initialization. Deploy
  with thornbots_pkg #76, bridge #46 and MCBV3 #141; firmware C++ changes are separate.

- The emulated pitch encoder zero (`kPitchOffset`) is now -0.26, the firmware SENTRY `PITCH_OFFSET`
  after MCBV3 `ce4aebe` (was a stale -0.09). It is only the absolute-encoder zero, not head geometry.
  `test_mcb_motor` now parses the firmware header and fails if the two differ.

- Correct the Season 2 side wall position and regenerate its field meshes.

- `OpponentMover` with `path_hz` no longer waits 5 s wall for a path sample no producer makes. Its
  first sample is stamped with the producer's first tick (17 ms at 60 Hz) and is resent during the
  board boot; with the Renode backend (about 85 s of boot) it reached the mover before the clock left
  zero, so the step before the first tick waited for a tick-0 sample, stalled gz and every Renode
  stage died at its first release with `lockstep timeout: gz not held at 0.020 s` (sim `9360b27`).
  Before the first tick the model now holds still, as it already did when the sample arrived later
  (hosted). Hosted runs are unchanged. See the
  [investigation](docs/t17-consistent-runs-2026-11-05.md#renode-bring-up-regression-found-by-the-lifecycle-repeats-2026-11-07).

- `estimation_suite` and `shot_hit_suite` drop their simulation-clock callback (which holds the sampler
  node) on every exit from a test body. After an interrupt a failed ASSERT left it in a static, so the
  node was destroyed at exit against Fast DDS's singleton and the suite hung past launch's 5 s SIGINT
  window or aborted: `tracking:kill` failed 7 of 155 runs before, 0 of 100 after.

- With remote DDS off (the default) the sim launches now use thornbots_pkg's loopback
  `fastdds_local.xml` and no `ROS_AUTOMATIC_DISCOVERY_RANGE` instead of the `LOCALHOST` range. Under
  `LOCALHOST` a hosted `mcb_parked` cell timed out its first lockstep hold (`cv_target at 0.025 s,
  no ack`); with the profile it passes and sends no packet to the Tailscale range (the only
  off-box traffic is gz-transport multicast). Needs the matching thornbots_pkg change.

- The sim launches' `foxglove` argument now defaults to `$THORNBOTS_FOXGLOVE` or false (was true), and
  a new `remote_dds` argument (`$THORNBOTS_REMOTE_DDS` or false) keeps DDS on the machine: no
  profile with Tailscale peers, and the pinned UDP-only nodes on loopback-only twins
  (`sim/dds_switch.py`). Pass `foxglove:=true` to watch a run; `remote_dds:=true` for cross-machine tests.

- `gz_bridge` frees its ROS context before `main` returns and initialises rcutils logging before
  installing the signal handler. `ros_gz_bridge`'s node is referenced from its own handles,
  services and timer, so the Fast DDS participant and rmw's graph-listener thread outlived `main` and were
  destroyed against each other in static destruction (about 2% of early interrupts killed a bridge
  with SIGSEGV, SIGABRT or "pure virtual method called"). Teardown is bounded by a 3 s watchdog that
  logs `teardown exceeded 3 s` (a bridge once ignored SIGINT and SIGTERM for 15 s in the participant's
  destruction). `tools/bridge_teardown_stress.py` repeats the interrupt. See the [investigation](docs/lifecycle-2026-11-05.md#2026-11-06-the-fast-dds-bridge-race-and-the-rtf-gate).

- `scan_odom_gate` and the `ekf_pre` lockstep chain release rf2o's odometry to the EKF at a
  fixed hold before an EKF tick instead of at a wall-timed moment, and the E2E stack sets
  rf2o's `extrinsic_lookahead_s` to 1 ms (`rf2o_extrinsic_lookahead_s`). rf2o's scan odometry
  is now bit-identical between runs, the EKF's tick membership no longer varies, and the
  Jetson-to-MCB read stream matches for 800+ lines (was 19). See the
  [investigation](docs/t17-consistent-runs-2026-11-05.md).

- Repeated hosted runs now write identical `shots.jsonl` and `states.jsonl`: three unthrottled runs of
  every `mcb_parked` cell (1883 / 14468 records), `mcb_drive` (109 / 1148) and `mcb_match` (329 / 1109),
  with 0 lockstep timeouts and 0 latest-TF fallbacks. The EKF is the Thornbots `robot_localization`
  fork (`ekf_deterministic_order`; the E2E stack refuses to start on the stock package) and its
  queued-stamp ack gates POSE delivery and rf2o's release; coordinator ack groups take `@hold` and `@tick`
  exact stamps; `target_driver`, `match_environment` and `OpponentMover` step, stamp and select path
  samples by tick, parameter changes carry the harness tick they were made at, and in `mcb_match` the
  opponents' heads are set by the mover from the path message instead of gz PID controllers; the scorer
  counts windows in chain ticks (`run_to`, `tick_s()`) and waits for the lockstep status without stepping.
  AMCL's map-frame errors moved from `shots.jsonl` and `states.jsonl` to `poses.jsonl`.
  `run_suite.sh` waits for the previous run's gz-transport advertisements to expire before launching.
  No robot behavior changes (all options are off by default). RTF=1 and gz-two-core runs match
  too ([investigation](docs/t17-consistent-runs-2026-11-05.md#2026-11-06-pass-3-the-remaining-timing-races)).

- Every Jetson-side UART producer is a lockstep chain (`producer_chains`, on with epoch-zero
  startup): the coordinator takes any-of (`a|b`) and counted (`~topic`) ack groups, lagged
  and aligned holds (`lag_s`, `align_s`, `start_s`), a boot hold and a per-hold bridge flush;
  the MCB plugin holds at a delivered POSE until `pose_consumed` reports it; `lidar_scan`
  draws lidar noise keyed by (seed, stamp, beam) instead of gz's unseeded generator;
  `mmm` is not launched. `MCB_UART_TRACE` now also logs the bytes. See the
  [investigation](docs/t17-consistent-runs-2026-11-05.md).

- `MCB_UART_TRACE=<file>` logs each Jetson-to-MCB read (sim time, bytes) from the MCB
  plugin, for finding the first input that differs between runs. T17 measurements and
  the remaining producer-ack work: [investigation](docs/t17-consistent-runs-2026-11-05.md).

- The scored E2E harness is a lockstep chain: it ticks every 50 ms, holds physics at
  each tick until it has decided, ends bring-up at a fixed 10 s of sim time, starts
  every cell on a whole simulated second and scores only inside an explicit window.
  The MCB plugin serves its parameters from its own thread and applies a change on
  the next step, so harness changes land on known steps. The harness prints each
  chain's holds and wall wait, the longest-holding chain and RTF.

- Seeded noise is keyed by (seed, robot, stamp[, panel]) instead of one shared
  stream: `detector_standin` ray noise and `match_environment` ghost aim noise
  no longer depend on message arrival order (`keyed_noise.hpp`, unit-tested).
  Ghost aim noise values differ from the previous stream's for the same seed.

- E2E lockstep stages run `point_to_cv_target` with `allow_latest_tf:=false`:
  its TF reads are stamped, not the newest to arrive, and each miss is counted on
  `/point_to_cv_target/latest_tf_fallbacks`; the harness fails a run with any.

- Epoch-zero startup is the default for lockstep E2E stages: gz starts paused,
  the coordinator releases only after detector, aim timer, opponents, MCB, robot
  spawn and a new `startup_barrier` (every stack node in the graph for 2 s) are
  ready, and the 8 s robot-start and 2 s spawn wall timers are gone from that
  path. Hosted, Renode, scored, driving and match stages are all accepted
  (the earlier hosted-only, explicit-firmware and no-scored restrictions are
  removed); startup limits are 90 s hosted and 1200 s board. The EKF starts at
  epoch zero from the spawn start (`seed_known_team`), and `initial_pose_setter`
  gives AMCL its pose once TF exists.

- Coordinated simulation-time UART is the default for every lockstep E2E stage on
  both backends (`uart_deterministic:=auto` follows `lockstep`; `false` or
  `lockstep:=false` keeps the legacy PTY). The scored harness exercises it with
  the hosted fixture and the Renode board.

- Check for Gazebo before starting any MCB E2E suite through `run_suite.sh`.

- Sim runs now end with one SIGINT per process and leave nothing behind, on completion,
  Ctrl-C, SIGTERM, SIGHUP and a SIGKILLed shell ([contract](README.md#startup-and-shutdown-contract),
  [evidence](docs/lifecycle-2026-11-05.md)). gz sim starts as the launch's direct child (`ros_gz_sim`
  ran it under `sh -c` and orphaned the server); `LaunchTree::stop()` signals the leader instead of
  the group, so nodes exit 0 instead of -2, and reports a SIGKILLed survivor (`clean()`), which fails
  the E2E suite; `gz_bridge` replaces `parameter_bridge`, which exited without `rclcpp::shutdown()` and
  crashed in Fast DDS teardown about one run in five; `head_slider_relay` no longer deadlocks on
  shutdown; `McbFirmwareSystem` stops quietly instead of throwing when gz is stopping; `run_suite.sh`
  forwards INT/TERM/HUP behind `guarded_exec`, and the E2E, estimation and aim launches run their
  suite directly. The checker rejects SIGTERM/SIGKILL escalation and notes every non-zero exit.
  `tools/lifecycle_check.sh` is the acceptance test. The board adapter exits at once on SIGINT/SIGTERM and Renode, which
  wedges if SIGINTed mid-command, has SIGINT blocked and is stopped with SIGTERM; the gz lockstep gate, the firmware
  waits and `robot_spawn_ready` yield to a stop request, so `kill_launch.sh` and a Ctrl-C during the roughly 100 s
  board boot stop the stack.

- Sentry aiming moved to the MCB: `CV_TARGET` is a 13-byte idle look point and
  `TARGET_STATE` (id 7, 80 bytes) carries the tracked armor model; the emulator's
  protocol, firmware/bridge tests, E2E harness and bench launches follow it with no
  old-format fallback. The aiming and estimation benches run `mcb_aim_standin`,
  which compiles the firmware's `AimPlanner.cpp` from the checkout (skipped
  without it) instead of `point_to_cv_target`; `cv_head_aim` follows its aim.
  E2E no longer passes `gimbal_lag_s`, `chase_*`, `firmware_latency_s` or `v_muzzle`,
  and its aim-point diagnostics and Jetson fire-request shots are gone. Aiming
  bench floors re-measured ([measurement](docs/mcb-aim-planner-2026-11-04.md)).
  `e2e.launch.py` restores the south idle look for `mcb_parked`.

- Add optional epoch-zero `readiness_topics` to strict lockstep startup.
  The coordinator holds until every latched readiness message has stamp zero
  and Gazebo confirms a gate hold at zero; a separate bounded startup timeout
  reports missing topics. Invalid readiness and gate failures stop startup.

- Add an opt-in `initial_position` startup to `opponent_driver`: it spawns
  the opponent once, publishes a transient-local `~/ready` only after the
  paused world is confirmed at sim time zero, and exits 1 on collision, wrong
  pose, nonzero epoch or timeout. The legacy odometry spawn is unchanged.
  `test_opponent_startup` runs it against the real paused ARCC field.

- Observe Jetson UART input only before a firmware cycle, so bytes arriving
  during that cycle cannot be delivered as if they had arrived earlier.

- Add an opt-in simulation-time UART relay fixture. Verified frame capture
  stamps and publication acknowledgments are still required for lockstep.

- Move historical localization, sensor and gimbal experiments into dated package history; preserve README anchors and current instructions.

- Clear estimation reset acknowledgements before sending the reset request,
  and acknowledge scorer pacing handoffs before writing between-cell results.
  Scored lockstep deadlines and native log rejection remain unchanged.

- Consolidate live software/robot commitments in workspace ROADMAP/ROBOT_TESTS; retain dated reports as evidence.

- Adopt the team's 2026-10-26 low-resolution CAD (#48) and remove
  `simplify_urdf`, its `sentry_v2.yaml` config and vendored mesh decimator;
  edit `urdf/sentry_v2/` directly. `camera` is the CAD's RGB FOV apex
  (detections are RGB-deprojected), not the IR apex.
- Shots fly at the sentry's 22 m/s (was 24 in E2E ballistics, 25 in the
  gz-free aiming bench and ghost lead), matching MCBV3 and `v_muzzle`.
- Match the robot's timed 20 ms indexer request-to-exit: a ball now leaves
  0.045 ball into a feed from the pre-indexed rest (was the next chamber
  boundary, 94 ms), once per feed. E2E stages pass `firmware_latency_s` 0.020.
  Hosted firmware tests pin the 20 ms exit and the held pending shot.
- Record where each scored shot crosses its panel (`panel_right_m`,
  `panel_up_m`, and `crossing_panel` for ballistic stages) in `shots.jsonl`.
  Hosted MCB firmware tests expect the barrel-offset yaw from MCBV3.
- Bound E2E referee parameter requests by a two-second steady-clock deadline.
  Lost responses now release the pending request and resend current match
  state; three consecutive timeouts fail explicitly. This prevents a lost
  bring-up response from leaving driving stages in `drive=stop`. Physical
  robot control is unaffected.

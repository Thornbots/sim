# sim

sim holds the robot's integration tests. The localization drift suite starts a
`gz sim` model of the ARCC Season 2 3v3 field, spawns the `sentry` robot from
`urdf/sentry_v2.urdf.xacro`, and runs the real `thornbots_pkg` stack against
it. The two CV benches run no gz. The aiming bench scores the MCB's aim planner
(the firmware's own, see [MCB aim stand-in](#mcb-aim-stand-in)) against a perfectly known target; the estimation bench scores how well the tracker
turns noisy detections into a target model. The split is documented in the
[CV interface](../thornbots_pkg/README.md#cv-interface); historical results
are in [CV bench observations](docs/cv-bench-results-2026-09-28.md).

`ament_cmake` builds the runtime nodes, Gazebo components, GTest harnesses,
unit tests and offline CLI tools in C++17. Python remains for ROS launch
files, their small display/event/constant adapters, and ament lint tests.
The [native port map](#native-port-map) identifies the shared implementations.

`/cmd_vel` remains a bare `Twist` because gz's diff-drive interface and the
harnesses expect it; this is the workspace timestamp rule's standard-interface exception.

## Run the tests

The hosted MMM end-to-end suite runs compiled sentry firmware, the real UART
bridge and `auto.launch.py`'s `mmm`, SLAM reset and map save service. Initialize
MCBV3 and its build tools, build the [hosted firmware](#mcb-emulator), then
build `sim` with the matching firmware checkout present. Run in a fresh,
isolated ROS domain with no other stack:

```sh
MMM_EVIDENCE_DIR="$HOME/mmm-$(date +%Y%m%d-%H%M%S)" ros2 run sim mmm_suite
```

Use a Linux filesystem for this directory; Mac shared mounts can reject the
standard library's file copy during map finalization. Archive the directory
before removing a disposable container. The suite keeps frame traces, process
logs, measurements and map bundles. It covers telemetry load, bidirectional
drop/CRC faults, UART backpressure, bridge/firmware restarts, the sole PING
publisher, mapping restrictions, setup/save failures and validated saving.
The private hosted control socket supplies start/save and DBUS sticks without
operator bindings. The hardware build excludes it; firmware unit tests check
that boundary. LED indication is inferred from Ready state, while beep timing
comes from the firmware's Ready timer. Hosted loop execution time does not
represent board scheduling. This suite applies firmware velocity setpoints to
Gazebo's velocity controller; it does not measure the CAN motor plant or board
drive dynamics. Motor-force tests remain in the MCB physics suite.

During bridge restarts the harness keeps stepping firmware and servicing ROS
while the owned process shuts down. This preserves control and callback timing
through the disconnect instead of introducing a shutdown-length relay pause.
The boot snapshot records chassis heading independently of turret motion.

The `BothTeams/TeamBoot.*` cases use the real firmware/bridge and Gazebo scans
with REF_SYS held at the UART relay. They assert AMCL is absent through missing
and invalid team data, then release the real team frame and check raw `/odom`
near zero, `/localization/odom` near the red/blue field start, and the absolute
wire RELOCALIZE at the field start with rf2o/EKF enabled.
This case overrides red to `(-5.0, -2.6)` and blue to `(5.4, -3.35)`,
with matching Gazebo spawns, to catch mirrored/default-only team seeding.
They drop the first RELOCALIZE and require a later absolute retry to unlock
actual firmware navigation. A goal at that fix must command no translation;
a displaced goal must drive. Separate both-team mapping cases check the first
published map pose is `(0, 0)` while navigation keeps its field offset. Run these cases
with a fresh evidence directory:

```sh
MMM_EVIDENCE_DIR=/tmp/team-boot-evidence ros2 run sim mmm_suite --gtest_filter='BothTeams/TeamBoot.*'
```

`BothTeams/TeamBoot.GatedNavigationTracksTruthUnderDrift` drives two 0.6 × 1.2 m
loops at 0.4 m/s with 15% pod scale error and 0.025 m/s accumulating x drift.
It drops the first startup fix and scores **actual firmware-held navigation**
x/y from the private hosted `MappingStatus`, not TF or the last requested fix.
It compares the last received firmware status (one 5 ms fixture tick old) with
current Gazebo truth and reports RMS/p95/max error, together with local
and global pose errors, global xy std and pose age. The proposed held-position
p95 gate is 0.35 m; `AMCL_RELAY_BASELINE=1` records the old policy without
applying that new gate. Use a fresh `MMM_EVIDENCE_DIR` for every repeat.
The [dated investigation](../docs/investigations/absolute-relocalize-2026-11-11.html)
records three runs per team before and after. Hosted scheduling and this
low-speed fixture do not establish physical robot accuracy.

No scored stage runs YOLO or camera occlusion; detections are truth stand-ins.

Build first on a fresh container (see Build). Each test starts its own sim and
`thornbots_pkg` stacks, so stop anything you already have running.

The localization suite runs `amcl` with the EKF by default, like
`auto.launch.py` (`backend:=` picks another). Its ten scenarios
are listed under Notes:

```bash
source /workspaces/isaac_ros-dev/install/setup.bash
ros2 launch sim localization_tests.launch.py
```

`suite:=ekf` runs the EKF ground-truth test instead. It is on demand, not part
of the standard run: run it after changing the EKF or rf2o config.

With a display, both suites open a Gazebo view over the drive loop and an
RViz view of the field map, lidar and recent pose trails. The trails compare
Gazebo truth, raw odometry translated by its boot position, and EKF odometry
before map correction. The drift suite also shows the corrected map pose.
Trails use the colour-blind-safe Okabe-Ito colours, widest first so overlaps
stay visible: truth white (the robot is a dark-rimmed white disc with a heading arrow),
raw odometry orange `#E69F00`, EKF sky blue `#56B4E9` and map pose magenta
`#CC79A7`. Lidar points are small, translucent light grey.
The EKF suite displays the saved field map for reference with its map
backend disabled. Use `headless:=true` to skip the two viewers.

For the image bench CPU inference node, run `bash src/sim/scripts/image_bench_deps.sh`
from the container workspace root and source `install/setup.bash`. This installs
ONNX Runtime for the current user and builds the shared YOLO26 decoder without
Isaac components. Set the node’s `model_onnx` parameter to the model path.

The CV aiming bench runs ten shot-hit cases, all with lead on: a stationary
target, then 0.5, 1, 2 and 4 m/s, first with flat panels and then with
neighbouring panels staggered 10.39 cm apart vertically (about 83% of a
panel's 12.5 cm height, with even-numbered panels lower)
(`panel_layout:=` picks one). In the default configuration it also runs
`ShotShooterSuite.MovingShooterAndLeadBeatsNoLead`, covering moving-shooter
strafe (0.5, 1, 2 m/s), moving target while strafing (1 m/s), radial motion
(1 m/s), rotating-chassis velocity transform (1.5 Hz + 1 m/s strafe), and
`shooter_vel_lead` on vs off (unled runs are not logged to `scores.jsonl`).
It launches the stack once and only changes the target and shooter drivers
between cases. Each case settles disarmed for 3 s and then starts cold
for a 30 s firing window. The score averages hit rate and hits per expected shot.

There is no gz, robot or tracker. `sim_clock` publishes `/clock`,
`point_shooter` puts `root` in `odom` (`POINT_SHOOTER`, 0.4 m up) and
publishes `/dji_serial_bridge/pose`, `target_driver` moves the phantom target and
`target_state_truth` publishes its true `TargetState` on `/cv/tracker/target_state`.
The Jetson [target manager](../thornbots_pkg/README.md#target_manager) feeds
managed assignments, updates and clears to `mcb_aim_standin`, which runs the
firmware's `AimPlanner`. Each shot leaves
`root` toward the newest stand-in aim (an `odom` point) before its exit time, carrying
`root`'s velocity. The perfect gimbal follows the planner's rates between
5 ms replans. RViz shows the target's panels and one-second shot traces with
green hits and red misses. The bench needs the firmware checkout at build time
(`mcb_aim_standin` is skipped without it). The
[2026-11-04 measurement](docs/mcb-aim-planner-2026-11-04.md) compares it with
the Jetson planner's numbers.

`real_time_factor:=0` (the default) runs it as fast as the stack keeps up.
`sim_clock` waits for the manager, stand-in and scorer to match their DDS endpoints
before advancing time. It steps sim time by up to 2 ms and paces on
`/cv/manager/input_ack`,
`/dji_serial_bridge/pose`, the stand-in's `/cv/target/tick` and the
scorer's `/bench/progress`. The scorer reports a tick there once it has handled
that tick's aim or a later one, so a slow scorer slows the clock instead of losing aims;
an aim lost anyway stays missing from the score. If a reader misses a held clock tick, the clock
publishes it again. One scorer node serves every case and isn't spun between them, so
the clock holds there; nothing between cases may wait for sim time. A topic silent for
0.5 s (30 s for the scorer), or with no publisher left, stops holding it, with a warning.
`lost truth` in a case's result counts truth samples missing from its window. A fixed
`real_time_factor` above 0 does not wait. Use `:=1` as the control;
[dated pacing comparisons](docs/cv-bench-results-2026-09-28.md#clock-pacing-observations-2026-09-25-and-2026-10-01) record the measured tradeoff.

The [MCB aim stand-in](#mcb-aim-stand-in) owns planner modes and overrides.
The scorer replays the [launcher limits](#launcher-heat) over the whole
firing window. Chase can fire whenever both gates permit it. Crossing mode
gets one opportunity each time a panel faces the shooter, shifted back by
the estimated flight and feed times. The default `spin_mode:=firmware` uses
the firmware's own cutout (`AimPlannerConstants.hpp`). The floors were
measured in this mode with the launcher limits active. Each cell has
its own floor in `FLOORS` (`include/sim/shot_floors_data.hpp`), the lowest score
over three runs minus 10 points. Forty cells are measured: both layouts on
lateral, radial and diagonal with a still shooter, and lateral at
`shooter_speed:=1.0`. Any other cell falls back to the placeholders and says so. `target_path:=radial` or `diagonal`
moves the target along the camera ray instead of across it, and
`shooter_speed:=1.0` bounces our own chassis along y (within 1 m of
`POINT_SHOOTER`) through every case.

Every scored shot goes to `shots.jsonl` in `--log-dir`, one JSON object per
line: the case, whether it hit (the ray crosses a facing panel's canted
0.135 x 0.125 m face), how far outside that face it crossed
(`off_face_m`), the miss distance from the panel centre split into its
offset right of, above and ahead of the shot (ahead is along the target's
travel, so positive means the shot trailed), the panel and incidence angle,
the target's velocity, the target rotation it arrived in, and the stand-in's
plan-to-exit delay (`delay_ms`). Each case also prints the mean of those offsets over its misses.
`panel_hits.jsonl` holds one line per case with the hits on each panel (front,
left, back, right) in each target rotation. It is for reading, not scoring.
`scores.jsonl` holds each case's score, expected shots and launcher violations.
Each invocation overwrites its log files. For a full repeat, set a distinct
`log_dir:=` for each configuration and concatenate the four checker-accepted
`scores.jsonl` files into one file. Use the three combined files for the floors:

```bash
ros2 run sim shot_floors run1/ run2/ run3/
```

```bash
source /workspaces/isaac_ros-dev/install/setup.bash
ros2 launch sim shot_hit.launch.py
```

To compare panel switching with a stationary target initially facing 45 deg,
set `only_stationary:=true target_yaw_deg:=45`; for a slow turn at 0.2 rad/s,
use `target_spin_hz:=0.0318309886`. `panel_switch_margin_rad:=` optionally
overrides the stand-in's margin; empty leaves the firmware's 0.3 rad in force. For
three runs at each margin for both scenarios, use distinct log directories:

```bash
for repeat in 1 2 3; do
  for margin in 0 0.2 0.3; do
    ros2 launch sim shot_hit.launch.py only_stationary:=true target_yaw_deg:=45 panel_switch_margin_rad:=$margin log_dir:=/tmp/shot45-$margin-$repeat
    ros2 launch sim shot_hit.launch.py only_stationary:=true target_yaw_deg:=45 target_spin_hz:=0.0318309886 panel_switch_margin_rad:=$margin log_dir:=/tmp/slow-spin-$margin-$repeat
  done
done
```

`model_yaw_jitter_rad` adds a synthetic 4 Hz sinusoid to the published target
model's yaw only. Its default is zero, which preserves exact truth; true target
odometry and panel-hit scoring stay unchanged. `scores.jsonl` records the
scenario settings, aim yaw and pitch total variation, and selected-panel flips.
Angles are measured from each scored CV aim to the newest shooter position;
total variation sums shortest angular differences. A selected panel is the
nearest predicted panel center to the aim point at the aim stamp plus a rough
flight time (aim range divided by muzzle speed); the first sample establishes
the panel and is not counted as a flip. Future panel centers use current
truth velocity and angular rate beyond the newest odometry sample. The
[2026-10-11 measurement](docs/panel-choice-2026-10-11.md) compares exact-yaw
controls and synthetic jitter; no measured hit-rate floors are assigned to
these custom cells.

The suite launch commands return a nonzero exit status when GTest fails,
including collection errors, after shutting down their stack. Check the
GTest summary as well as the measured hit rates: diagnostic-tier completion
is not an accuracy guarantee. `tools/check_bench_log.cpp` also rejects failed
GTest summaries and clock or lockstep stalls.

The images estimation test applies the same accuracy limits as the emulator; it
requires at least 50% of frames to contain detections and compares two loaded runs.
Both modes take a state's arrival age from the later of its input-frame and
state stamps (the lockstep arrival time), including the age of a held state.

`bench_world` also has an experimental `cv_source:=images` mode. It renders
960×540 RGB and aligned millimetre depth from panel truth and publishes camera
info and identity depth-to-colour extrinsics. `face_variant:=sticker` (default)
or `dotmatrix` chooses the face; `class_id` selects both glyph and colour.
`estimation.launch.py` gives the rectifier those topics,
`input_mode:=armor_keypoints` and identity extrinsics as parameters, both rotation
and translation; it runs no extrinsics relay. Images mode requires
lockstep and at most one frame per clock step. It waits for each matching
panel array and, when non-empty, the tracker acknowledgement. The rectifier
uses matching capture stamps for depth and keypoints.

The CV estimation bench scores tracking, not hits. `bench_world` (C++)
is the whole world in one lockstep loop: `/clock`, the phantom target through
the aiming bench's ten cells plus a still one at 45 deg (`stationary45`, two
panels in view), our chassis and head, `/dji_serial_bridge/pose`, the head controller and
the detections off our head's camera. `target_selector` and `target_tracker`
build the `TargetState`, and `mcb_aim_standin` (aim only, `fire_enabled:=false`)
aims the head; nothing fires. Each case starts with one parameter set (`case_seed`, the cell's
CRC): the target at its path start and its yaw (0, a panel square to us,
except `stationary45`), our chassis at the origin, every schedule and the
blackout restarted, and detections off for 1 s (`case_hold_s`) while the
head turns to the truth, so the tracker starts a fresh track. Then it
scores every state for 3 s + 30 s against the truth at the state's own
stamp, so a late stamp scores as error. Detection noise is drawn per
(`seed`, `case_seed`, frame, panel), not from one stream, so a cell sees
the same noise on every run whatever ran before it or where the head
pointed; `seed:=` samples another draw. At `real_time_factor:=0` the loop
waits on the nodes under test, and the same seed gives byte-identical
logs. `/clock` holds at 0 until
`mcb_aim_standin` and `target_tracker` are up, so its 1 ms
timer starts at 0 and each case starts on a 0.1 s boundary (`case_align_s`).
A step's detections go out only once the tracker's `/cv/tracker/clock_ack`
shows it reads the last `/clock`, since it stamps `TargetState` with `now()`;
`/clock` then waits for the tracker to echo each one on
`/cv/tracker/measurement`. Each step then goes first to the stand-in on its own
remapped clock, `/bench/standin_clock`, and the loop waits for its tick (it ticks
every sim ms). Only then does `/clock` move, and the loop waits for
`target_manager`'s `/target_manager/tick_ack`, sent once the stand-in has consumed
whatever that 5 ms decision tick sent. So a timer refresh or clear reaches the
stand-in at the same sim ms on every run. After each pose the loop also waits for
`/tf` to show it on `tf_ack_frames` (`root`, `head_pitch`): under load
`robot_state_publisher` otherwise queues and drops joint states, and the tracker
interpolates its camera pose across the gap. With emulator detections the tracker
runs with `tf_lookahead_s:=0.001`, as in E2E; images mode holds the world at the
frame, so the newest sample is the frame's own. The scorer
only paces, up to `pace_slack_s` behind. The loop also waits for
the manager's input acknowledgment, which waits for the stand-in's consumption
acknowledgments on `/cv/target/managed_ack`, and for a publish tick's indicated
aim point to arrive. Separate DDS topics
can arrive in either order; a publication acknowledgment alone does not
prove that the next consumer has processed its input. A loaded host only slows
these waits ([why](#lockstep-waits-and-load)); a topic whose publisher is gone stops
gating, and one that stays silent past `max_wait_s` (60 s wall, a deadlock guard)
is logged as a lockstep timeout, and that run may not repeat.
The estimation scorer uses `/bench/pacing` (`std_srvs/SetBool`) to hold the
world between cells. The suite launches `bench_world` with `start_paused:=true`,
so `/clock` holds at 0 until the first cell. Each cell's progress stops at the
last truth before its end, and pacing off holds the world at the last step that
progress allows; latched `/bench/paused` carries that progress, so the scorer
knows the hold has taken it. The hold, and so the next case's start, is a
function of sim stamps alone, not of when the request arrived. A
`real_time_factor` above 0 holds between cells too, but at whatever step the
request finds it past that progress, then resumes at the rate; it waits on no
node, so its runs do not repeat. With the world
held, the scorer sends the next cell's parameters, then enables pacing. Active samples keep their carried truth stamp
on `/bench/progress`. The handoff does not disable tracker/aim gates or change
the scored watchdog. Missing or rejected handoffs fail the run.
See the [harness investigation](docs/de-harness-2026-11-02.md) for validation status.
The 12 cells take ~30 s on the Mac, or ~7 min in real time (`real_time_factor:=1`):

```bash
source /workspaces/isaac_ros-dev/install/setup.bash
ros2 launch sim estimation.launch.py
```

Per case it prints how long the facing panel's error took to stay under
5 cm, the fraction of states valid, and the mean and p95 over the last 30 s
of: the facing panel's error (the panel the aim node targets), all four panels',
center (also split along and across the ray from us), velocity, yaw (mod a
quarter turn), spin rate, radius and height per pair. `blackout:=true` drops every detection for 0.3 s in each 2 s.
`camera_latency_s:=0.03` stamps detections late and tells the tracker to
undo it (`tracker_camera_latency_s:=0` to leave it undone).
`shooter_speed:=1.0`, `target_path:=`, `speeds:=` and `panel_layout:=` work
as on the aiming bench, and `process_noise_accel:=` sets the tracker's.
`process_noise_radius:=`, `panel_radius_m:=` and `radius_prior_std:=` override
the tracker's radius noise, initial radius and radius prior standard deviation;
empty values use the node defaults declared in `target_tracker.cpp`.
`log_innovations:=true` opts into the tracker's innovation diagnostics.
**The default bench doesn't cover plate normals yet**: like the runs its limits came from, it
sends none, so a pass says nothing about how the tracker uses them. `normal_model:=` turns
them on:

- `node` sends what `roi_depth_node` would. It puts 1 px noise on the four light-bar ends in
  the robot's 960×540 colour stream, then runs that node's own solver, noise model and flip
  check (compiled from the `Realsense_ROI_Depth_Rectifier` checkout). A normal whose two
  solutions it can't tell apart is withheld, so on the placeholder plate about 40% arrive
  head-on at 3 m and almost none at 45°. The pixel noise is drawn apart from the position
  noise, though on the robot one causes much of the other.
- `analytic` sends the [emulator's](#target-driver--cv-target-emulator) noisy normal without
  that check, dropping only those that face away: about half head-on, nearly none at 45°. That's
  better than the robot gets. Only here does `normal_flip_probability:=` mirror some.

**With `node`, six head-on still cells fail their 0.02 rad yaw limit.** That's how the tracker
uses normals, not a bench error
([Realsense_ROI_Depth_Rectifier#37](https://github.com/Thornbots/Realsense_ROI_Depth_Rectifier/issues/37)).
Once it's fixed we'll make `node` the default. `use_measured_normal:=false` makes the tracker
ignore normals.

`stationary_yaws:='10 20 30'` adds still targets turned that many degrees, as `stationary10`
and so on. They're measurements only, with no limits. Compare them with normals on and off when
changing the tracker: a head-on target alone can be passed by ignoring normals.

The still `staggered` cell on the lateral path starts the target at y = -2.4 m, where
its limits were recorded with two panels in view; every other cell starts at the middle.
The [G.1 investigation](docs/cv-estimation-g1-2026-10-15.md#matched-radius-and-prior-trials)
records the radius/prior screens and their full-matrix failures; no tuning
default or estimation limit is changed by that checkpoint.
`chassis_spin:=9` spins our chassis (rad/s, CCW) as a stand-in under
the head; firmware sentry spin is clockwise. The head holds world yaw as
the MCB's IMU loop does;
`yaw_bearing_damping:=` (N m s/rad, default 0, unmeasured) lets the spin drag
the head. A cell
passes on liveness until `LIMITS` in `include/sim/estimation_limits_data.hpp` has
limits for it. The table has 72 keyed cells, including 12 `chassis_spin:=9`
cells. The two default `stationary45` cells (`chassis_spin:=0`) still have
no p95 limits and pass only state-presence/valid-fraction checks. A 12/12
default run therefore does not establish accuracy for those two cells:

```bash
ros2 run sim estimation_limits run1/ run2/ run3/   # each a log_dir:=
```

`--keep include/sim/estimation_limits_data.hpp` keeps every cell the new runs
don't score, so one axis can get limits without rerunning the rest. It fails if
that file has no cells. Write the output to a new file: `>` onto the kept header
empties it before the tool reads it.

`estimation.jsonl` has one summary line per case and
`estimation_states.jsonl` one line per scored state.

The bench is one launch tree: the stack and the GTest that scores it. The
localization launch runs GTest, and GTest starts the sim once
(`run_tests:=false part:=sim`) and a fresh robot stack for each scenario
(`part:=robot`). Between scenarios it stops the robot stack, teleports the
robot back to spawn, removes anything a scenario spawned, and resets
`pose_emulator`'s noise state and parameters. `restart_sim:=true` brings the
sim up fresh for every scenario instead, the old behaviour and the control when
a verdict looks off. `spawn_yaw_deg:=5` turns the chassis that far off the spawn heading at every
reset; the real robot drifts 1-5 deg. Both
shut down when the tests finish, and Ctrl-C stops everything, stacks included
(under `run_suite.sh`, per the [shutdown contract](#startup-and-shutdown-contract)).
Each shared-sim robot startup gets one 30-second wait for its complete TF chain;
a failure ends that case without restarting the robot. Startup diagnostics name
the raw `odom->root`, navigation `nav_odom->odom` and backend `map->nav_odom`
links separately. E2E bring-up failures also report which links are missing.

The drift suite caps gz at 2x real time. Uncapped, a fast machine ran it at
3.8x and passed about as often, but `jerk_with_motion`'s typical error doubled,
and all 5 runs failed once a bag recorder shared the machine
([#212](https://github.com/Thornbots/sim/issues/212)). `real_time_factor:=0`
removes the cap. The ekf suite and the aiming bench default to 0, as fast as
the machine allows. Every test times itself in sim seconds, so sim speed
doesn't change how long gets scored. On the dev laptop with `sentry_v2`, the
drift suite runs about 1.2x real time, GUI or headless alike.

Add an argument to run part of a suite. `scenario:=odom_stuck` runs one drift
scenario; `backend:=mapping` builds a blank map, and `use_rf2o:=false`
uses raw odometry. This suite rejects `backend:=slam`: no pose graph ships,
and its launch has no saved-map override. Use `auto.launch.py` with an
explicit saved `map_file` for localization-mode SLAM outside this suite. For
the bench, `only_stationary:=true` runs the stationary case, `speeds:='0.5 1'`
picks the moving cases. A cell's spin depends only on its speed: 2 Hz at
0.5 m/s, 1 Hz at 4 m/s, linear in between and clamped outside. `speeds:=`,
`panel_layout:=`, `skip_stationary:=`, `only_stationary:=` and `-k` only choose
which cells run. A speed must print exactly in the cell name (at most six
significant digits), or the bench refuses it. A cell can still score slightly
differently alone than after others, because some nodes keep the previous
cell's target or path position; on the tracking bench that moved two of twelve
summaries by at most 0.0002. `headless:=true` drops the gz GUI and rviz from
either. `--show-args` on either launch lists the rest.

`tools/run_suite.sh localization_drift|ekf|aim|tracking|mcb_parked|mcb_drive|mcb_match|mcb_route [args]` wraps
these launches. It refuses to start over a running stack and needs `sim`
built and sourced. The localization and MCB E2E suites also need `gz`.
Each run writes `launch.log`, suite telemetry and `summary.json` to a new
`/tmp/sim_suite_<suite>.*` directory by default. Use `log_dir:=<path>` to choose
a fresh run directory for any suite.

```bash
src/sim/tools/run_suite.sh localization_drift scenario:=odom_stuck log_dir:=/tmp/drift-check
```

#### Run summary

`summary.json` is the run verdict. The last line is `PASS <suite> <summary path>`
or `FAIL <suite> <summary path>`, with exit status 0 or 1 respectively.
PASS requires a successful, uninterrupted launch, every selected GTest case
completed and passed, an accepting checker, clean teardown and complete
scoring evidence. A recorded run also requires a complete desktop and clock
capture. Handled interrupts publish FAIL. A killed process can leave a run
directory without a verdict.

| Field | Meaning |
| --- | --- |
| `schema_version` | Schema revision, currently 1 |
| `suite`, `launch_file`, `launch_args` | Suite name and ordered ROS launch arguments, including wrapper defaults |
| `git_shas` | Built package and firmware revisions when supplied by the build. Set `SIM_BUILD_REVISIONS` to a JSON file mapping checkout names to their full build SHAs. An empty object means no build manifest was available. |
| `test_cases` | `expected` selected cases from the GTest plan, or null without a plan. `executed` counts cases that finished with a pass or failure. `passed`, `failed`, `skipped` and `cases` give native outcomes. A skipped or unfinished case prevents PASS. |
| `launch_exit_code`, `interrupted` | Raw launch exit status (null before launch) and whether the runner handled an interrupt |
| `checker` | Native checker verdict, exit code, reasons and per-log findings. Includes launch and nested stack logs from the run. Verdict is `PASS`, `FAIL` or `NOT_RUN`. |
| `teardown` | `clean` and shutdown reasons detected in the checked logs. Null means cleanliness could not be assessed. |
| `metrics` | Native `cells` or `phases` as described below. Partial results can be present on FAIL. |
| `capture` | Desktop/clock capture status and any failure reason. Null for a run without recording. |
| `verdict`, `reasons` | Final `PASS` or `FAIL` and the conditions that failed |

Aim cells include hits, scored shots and expected shots. Tracking cells include
state sample counts, valid fraction and steady-state error statistics.
Localization drift preserves the measurements and thresholds printed per
scenario. EKF reports its sample count and raw and fused error measurements.
Parked cells include the MCB hit rate and scored-shot denominator. Drive
phases include the native hit rate and scored shots. An MCB launcher exit whose
truth is not yet available is retried, not dropped; `mcb_drive`, like a parked
cell, fails if any exit in its window is still unscored after the drain.

Match phases report `sentry_scored_shots`, `accuracy_attempts`,
`referee_credits` and `valid_enemy_panel_contacts`. The valid contact rate
uses accuracy attempts against living opponents as its denominator. Each
fighting phase requires at least one such attempt. Approach can have zero.
The match also reports `scored_shots_by_robot`, `all_robots_friendly_contacts`
and its Sentry subset, `sentry_friendly_contacts`. These fields use the native
score aggregates. Per-impact telemetry can include extra events.

#### Startup and shutdown contract

One command starts a suite and one signal ends it, with no TTY and nothing
outside the launch tree to clean up:

- `run_suite.sh` runs the launch in its own process group behind
  `guarded_exec`, which resets signal dispositions and asks the kernel for a
  SIGINT when the shell dies. Ctrl-C, SIGTERM and SIGHUP on the script, and
  SIGKILL of the shell, each reach the launch leader as one SIGINT. The launch
  forwards it once to each child, so nodes exit 0 instead of -2.
- `launch/e2e.launch.py`, `estimation.launch.py` and `shot_hit.launch.py` start
  their GTest binary directly, not through `ros2 run`, whose Python wrapper
  ignores a lone SIGINT. The suites call `sim::die_with_parent()`.
- `estimation.launch.py` first calls `leave_sigint_to_launch`
  ([`sim/suite_exit.py`](sim/suite_exit.py)). Without it a SIGINT in launch's first
  second can raise `KeyboardInterrupt` in the task starting the nodes; launch then
  waits forever, or exits and orphans them. The other launch files do not call it yet.
- gz sim starts as the launch's direct child
  ([`sim/gz_process.py`](sim/gz_process.py)). `ros_gz_sim`'s own launch file
  runs it under `sh -c`, which dies on SIGINT/SIGTERM and orphans the server.
- The server is `gz_server` ([`src/gz_server.cpp`](src/gz_server.cpp)), the
  `gz sim -s WORLD [-r]` server without the ruby front end; the GUI stays
  `gz sim -g`. gz-common 5 runs `Server::Stop()` inside the asynchronous
  signal handler, on top of the interrupted sim thread, and the Sensors system
  waits there for its render thread. A SIGINT that landed while the sim thread
  held a gz-transport lock that the render thread also needed deadlocked the
  server, which then ignored SIGTERM until SIGKILL. `gz_server` blocks both
  signals in every thread and calls `Server::Stop()` from its main thread.
- `sim::LaunchTree::stop()` sends SIGINT to the leader only (a group for
  Renode and `ros2 run`), then expects the whole group to be gone. A member
  that survives is SIGKILLed and reported (`clean()` is false, the E2E suite
  fails, the checker rejects the log).
- The E2E stack launch marks shutdown before forwarding signals to its nodes.
  This lets the lockstep coordinator stop waiting if a UART or other producer
  exits first. A producer that disappears during a run still fails immediately.
  The harness holds its last tick while the stack stops. The X11 recorder sends
  SIGINT to the launch leader on interruption.
- The firmware process has its own process group on purpose, so a group SIGINT
  cannot kill it mid-tick; it exits when gz closes its stdin.
- The checker reports SIGTERM/SIGKILL escalation and nonzero node exits.
  When the E2E supervisor verifies that it reaped the owned stack and the
  native result is complete, a termination after shutdown is recorded in
  `teardown` without changing the scored verdict. An incomplete result or
  an unverified process group still fails.
- The coordinated E2E launch uses UDP for ROS transport in the sim launch
  and for the UART and robot nodes. The spawn verifier releases its Gazebo
  client once it has confirmed the spawn. The scorer disconnects its
  Gazebo truth subscriptions before stopping the publishers. `gz_bridge`
  takes SIGINT/SIGTERM on the executor thread,
  disconnects its Gazebo subscriptions, and destroys its ROS context on
  that thread. The launch supervisor still bounds a stuck shutdown.
  `tools/bridge_teardown_stress.py N MIN MAX OUT` exercises concurrent exits.

`tools/lifecycle_check.sh` is the acceptance test. For each of `mcb_parked`,
`mcb_drive`, `mcb_match` and `tracking` it ends a run by completion, Ctrl-C
(`int`), SIGTERM, SIGHUP and a SIGKILLed shell, then asserts that the shell is
gone within a bound, that no process, gz topic, MCB pty link or temporary world
is left, and that no log shows SIGKILL, SIGTERM escalation, a died process or
an unclean-exit note. A completed run whose own score gate failed counts as
completed and is reported separately. Run it in your container after building:

```bash
src/sim/tools/lifecycle_check.sh --repeat 3 --out /tmp/lifecycle      # BACKEND=renode for the board
src/sim/tools/lifecycle_check.sh mcb_parked:kill tracking:int         # selected cases
```

### Images mode

The estimation bench can render camera frames and run an ONNX armor model through
CPU inference and the depth rectifier. Build the image bench dependencies as
above, then supply an accessible YOLO26 ONNX model with input `images`
`[1,3,640,640]` and output `output0` `[1,300,18]`:

```bash
ros2 launch sim estimation.launch.py cv_source:=images
```

Images mode defaults to `isaac_ros_assets/models/yolo26/yolo26s_26_midseason_v4.onnx`
under the workspace root; `model_onnx:=/path/to/model.onnx` overrides it.
It renders 960×540 by default; `image_width` and `image_height` change the frame size.
The model must have a fixed square input and `[1,300,18]` output.
`face_variant:=dotmatrix` selects the alternate rendered face. Images mode uses
lockstep (`real_time_factor:=0`) and the bench AM02 light-bar geometry. The
images camera defaults to a 69° horizontal field of view; override it with
`image_horizontal_fov` in radians.
The bench defaults `image_confidence_threshold` to 0.1; set it for another
model or to evaluate a different confidence cutoff.

For an offline detector sweep from a container workspace, compile the renderer
and provide the shared decoder built by `image_bench_deps.sh`:

```bash
c++ -O2 -std=c++17 -I src/sim/include -I /usr/include/eigen3 \
  src/sim/scripts/panel_sweep.cpp src/sim/src/panel_renderer.cpp -o /tmp/panel_sweep
python3 src/sim/scripts/panel_sweep.py /tmp/panel_sweep /path/to/model.onnx \
  "$(ros2 pkg prefix realsense_yolov8_nitros_bridge)/lib/librealsense_yolov8_nitros_bridge_yolo26_c.so"
```

The table uses class 0 and covers both faces, 1–6 m and yaw from −60° to 60°.
A `1` means
at least one output passed the confidence threshold; it does not validate the
class, keypoints or range.

## Build

`Dockerfile.thornbots` installs neither `ros-jazzy-ros-gz` nor this package.
On a fresh container, run `install-sim.sh` once from a container terminal. It
installs gz from apt and builds `sim`:

```bash
cd /workspaces/isaac_ros-dev
sudo src/isaac_ros_common/docker/scripts/install-sim.sh
```

Rebuild after you edit the package:

```bash
cd /workspaces/isaac_ros-dev
colcon build --symlink-install --packages-select sim
```

Source the workspace in every new terminal. `sim` has no copy baked into
`/workspaces/ros2_ws`, so without this `ros2` can't find it:

```bash
source /workspaces/isaac_ros-dev/install/setup.bash
```

Keep `--symlink-install`. Without it `install/sim` holds copies, and your edits
under `sim/` do nothing until the next rebuild. If a change seems to have no
effect, check this before anything else, then `rm -rf build/sim install/sim`
and rebuild.

The sim RViz presets drain a short TF queue in batches on the GUI thread.
This keeps pose updates recent under rendering load and puts display teardown
on SIGINT on the same thread as pending transform callbacks. Older Jazzy
TF2 also invoked callbacks while holding the transform-request lock, which
could block cleanup of display message filters. See the
[Jazzy TF2 fix](https://github.com/ros2/geometry2/pull/989).
The sim launch entry point releases display resources before closing the
render window and shutting down ROS. Stock RViz can fail in OGRE map
swatch teardown when it closes the window first.

## More on the tests

`test_mcb_debug_bag` opts into the hosted-only [firmware debug flood fixture](../firmware/MCBV3/README.md#opaque-debug-blobs),
checks raw bytes through the real UART bridge and MCAP recorder, and verifies
90 Hz POSE / 10 Hz REF_SYS during the flood. It needs the built hosted ELF;
without it the test skips, like the other hosted-firmware tests.
[Verification](docs/mcb-debug-bag-2026-11-01.md) records the topic/bag bytes and control rates. The Renode
adapter already forwards arbitrary UART bytes; DEBUG requires no board hook.

`colcon test` runs C++ unit tests, Python launch and tool tests, and ament lint checks.
Integration executables are installed but are invoked only through launch.

| Tier | Files | Needs |
| --- | --- | --- |
| unit | `cpp/test_cv_head_aim.cpp`, `cpp/test_mcb_protocol.cpp`, `cpp/test_combat.cpp`, `cpp/test_target_odometry.cpp`, `cpp/test_depth_mm.cpp`, `cpp/test_panel_view.cpp` | GTest |
| unit | `cpp/test_cv_bench.cpp`, `cpp/test_suite_timing.cpp`, `cpp/test_match_routes.cpp`, `cpp/test_foxglove_layouts.cpp` | GTest |
| unit | `cpp/test_mcb_firmware.cpp`, `cpp/test_mcb_pty_link.cpp`, `cpp/test_mcb_bridge_pty.cpp`, `cpp/test_mcb_debug_bag.cpp` | hosted firmware; bridge and debug-bag tests also need ROS |
| ROS service | `cpp/test_e2e_referee.cpp` | scorer retries and bounded failure with dropped replies; no simulation |
| launch API | `cpp/test_suite_exit.cpp` | ROS launch, no simulation |
| lint | `test_copyright.py`, `test_flake8.py`, `test_pep257.py` | Python + pytest |
| integration: `localization_drift` | `localization/localization_suite.cpp` | gz-sim and a launch tree |
| integration: `aim` | `cv/shot_hit_suite.cpp` | a launch tree, no gz |
| integration: `tracking` | `cv/estimation_suite.cpp` | a launch tree, no gz |
| on demand: `ekf` | `localization/localization_suite.cpp` | gz-sim and a launch tree |

The scored suites are separate executables that a plain `colcon test` does not
run. It does start a gz server (`test_opponent_startup`, and `mcb_chicken_suite`
with hosted firmware) and, when its ONNX model is present, the images estimation
bench (`sim_image_estimation`), so stop other stacks first:

```bash
colcon test --packages-select sim
colcon test-result --test-result-base build/sim --verbose
ros2 launch sim localization_tests.launch.py
ros2 launch sim shot_hit.launch.py
ros2 launch sim estimation.launch.py
ros2 launch sim e2e.launch.py
```

The on-demand EKF ground-truth tier runs after an `ekf.yaml` or rf2o change:
`ros2 launch sim localization_tests.launch.py suite:=ekf`.

An integration run ends with a `suite timing` table: wall seconds per case
in sim start, bring-up, reset, settle, scored and teardown, and the RTF. A phase
only some suites have, such as E2E's `ingress` drive to centre, gets its own
column there. A phase timed inside another is not counted in the outer one.
Foxglove on port 8765 is off by default (`foxglove:=true`, or
`THORNBOTS_FOXGLOVE=true`, to serve it; benches run from `run_suite.sh` pass
their own). A GUI
run also opens the gz and rviz windows where a display opens, and runs
without them where none does. The CV benches fail a case whose stack lost
a node.
Before trusting a run's numbers, check its launch log, which `ros2 launch`
names at the top of its output:

```bash
ros2 run sim check_bench_log ~/.ros/log/<run>/launch.log
ros2 run sim check_bench_log /tmp/localization_drift_tests/*.log  # drift and EKF suites
```

It prints the result and the timing table, and exits 1 when a node crashed
mid-run, a GUI couldn't open or a wait gave up.

rf2o's match grades (`/scan_odom/quality`), for setting
`sentry_localization/config/rf2o.yaml`: record beside a suite, then
summarise.

```bash
ros2 run sim rf2o_quality record /tmp/q.jsonl   # Ctrl-C when the suite ends
ros2 run sim rf2o_quality summary /tmp/q.jsonl
```

The drift suite starts gz-sim once and a fresh `thornbots_pkg` stack for each
scenario, resetting the sim between them (see "Run the tests");
`restart_sim:=true` restarts gz per scenario instead. The aiming bench launches
its stack once for all its cases, through `shot_hit.launch.py
run_tests:=false` when GTest starts it. ROS topics are shared
across every process on the machine, so a stack you left running will corrupt
the measurements.

`clock_bridge.launch.py` owns Gazebo-to-ROS time publication and is included by
`sim.launch.py`. It uses the existing robot UDP-only DDS profile: a departed
reader's Fast DDS shared-memory port must not block the global clock callback.
Discovery peers, clock QoS and Gazebo timestamps are retained. The registered
`test_clock_bridge` exercises real clock delivery to five fresh ROS contexts,
checks continued advancement and teardown, and verifies the bridge maps no
Fast DDS SHM ports. It needs no Gazebo world.
The test explicitly uses normal bridge discovery: Jazzy's localhost-only RMW
mode adds SHM transport after loading XML, even for a UDP-only profile.

Rerun the drift suite whenever you tune `slam.yaml`, `amcl.yaml`, `ekf.yaml` or
the noise model. `gtest_args:=` forwards native GTest options on the
localization launch. All suite launches retain `pytest_args:=` as a
compatibility argument carrying native flags such as `--gtest_filter=*flat*`.

`headless:=true` turns off the gz GUI and rviz2, which are on by default.
`speed:=` changes the 4.0 m/s loop speed, but nobody has re-validated the
thresholds at other speeds.
`sentry_localization` copies its config, launch and map files into `install/`
at build time. After you edit its YAML, rebuild with `--symlink-install` so
later edits go straight through:

```bash
colcon build --symlink-install --packages-select sentry_localization thornbots_pkg
```

If a result looks unaffected by your change, `diff` the installed YAML against
the source copy.

Before you interpret a drift failure, read the notes below rather than the
script docstrings. The shot-hit suite runs one test per case and prints a hit
rate for each. Its pass conditions are in the `test/cv/shot_hit_suite.cpp`
assertions.

## Launch sim by hand

```bash
source /workspaces/isaac_ros-dev/install/setup.bash
ros2 launch sim sim.launch.py
ros2 launch sim sim.launch.py gui:=false rviz:=false     # server only
ros2 launch sim sim.launch.py x:=1.0 y:=0.5 yaw:=0.0     # spawn pose (z:= too)
ros2 launch sim sim.launch.py world:=/abs/path/to/other.sdf
ros2 launch sim sim.launch.py camera:=true               # add the depth camera, as the D435's topics
ros2 launch sim sim.launch.py model:=sentry              # the old collision-free model
ros2 launch sim sim.launch.py foxglove:=true             # Foxglove bridge on :8765 (default off)
ros2 launch sim sim.launch.py remote_dds:=true           # DDS visible off-machine (default off)
```

`model:=` picks the robot: `sentry_v2` (the default, from the CAD) or
`sentry`, the old model.

The camera is off by default, sensor and all: without `camera:=true` the
robot spawns with no camera sensor, so gz renders nothing for it. The
`camera` link and its TF stay, since the emulators and tracker place
detections through that frame.

The optional `sentry_v2` camera is depth only, 640x480 at 60 Hz. It is
available for manual depth-pipeline checks; no current suite enables it.
The match stages instead feed 3D truth through `detector_standin`. The optional
camera publishes the robot's D435 topics: `/depth/image_rect_raw` (16UC1 millimetres, 0 for no
data), `/depth/camera_info` and `/color/camera_info` (one lens, one set of
intrinsics), and a latched identity `/extrinsics/depth_to_color`. The gz
bridge and `depth_camera_emulator`, which converts gz's 32FC1 metres, run
in `camera_container`. A manual ROI-depth check must load `roi_depth_node`
into that container separately; `sim.launch.py` does not load it. See [depth transport measurements](docs/simulation-history-2026-11-02.md#depth-transport-measurements) for the earlier DDS loss and rendering cost.

These add synthetic wheel-odometry error. Drift and jitter are gated by
`odom_noise_enabled` (default off); the
[pose emulator note](#pose-emulator-odom-noise-model) explains each one:

```bash
odom_noise_enabled:=true    # master switch for drift + jitter
odom_drift_stddev:=         # random-walk step, m/callback (0.0005)
odom_jitter_stddev:=        # per-sample jitter, m (0.001)
odom_jerk_stddev:=          # trigger_jerk size, m (0.2)
odom_jerk_bias_enabled:=true odom_jerk_bias_x:= odom_jerk_bias_y:=
odom_slip_ratio:=           # fraction of each driven metre lost from /dji_serial_bridge/pose (0.0)
```

`spawn_target` adds the moving CV target. It is off by default, but when you
turn it on, all three `cv_*` degradations apply at the defaults below. Set them
to zero for a clean run:

```bash
spawn_target:=true            # target_driver, cv_target_emulator, mcb_aim_standin, cv_head_aim
target_speed:=2.0 target_spin_hz:=1.5
cv_noise_pos_stddev:=0.005    # Gaussian position noise, m, plus D435-like ray noise
cv_dropout_probability:=0.03  # per-sample detection drop, placeholder
cv_publish_latency_s:=0.06    # placeholder, not measured
```

`cv_camera_latency_s:=0.03` stamps detections 30 ms late. `mcb.launch.py` passes the
same value to `target_tracker`; with `sim.launch.py` and `auto.launch.py` in two
terminals, also give `auto.launch.py` `camera_latency_s:=0.03`, or the target's
position is wrong by 30 ms of its motion.

`e2e.launch.py` is the match test (`../docs/E2E_PLAN.md`). Every stage runs the
MCB emulator: the compiled sentry firmware (see Notes "MCB emulator") on a
pty, with `dji_serial_bridge` and `mcb_relay` on the other end, the real CV
chain from `target_selector` to `point_to_cv_target`, and no camera:
`detector_standin` feeds gz truth in place of YOLO and `roi_depth_node`.
Its optional `deterministic_epoch_zero` mode requires `use_sim_time` and an
observed `/clock` at zero while the clock is held there. It publishes a
reliable transient-local `~/ready` header only after its 1 ms timer is
initialized at zero; a nonzero first clock or a clock that advances during
initialization fails closed. Capture stamps are `ceil(index * 1000 / rate_hz)`
milliseconds (index starts at one). After all model poses cover a tick, it
publishes the detection array, including empty arrays, then a `~/consumed`
header with the same stamp. Missing truth does not produce an acknowledgment;
queue overflow or expired truth fails the deterministic detector visibly.
The mode is off by default; e2e launch enables it for the
[epoch-zero diagnostic](#coordinated-uart-fixtures).
`opponent_driver` has a matching opt-in mode: setting `initial_position`
(two finite coordinates, required with `use_sim_time`; `startup_timeout_s`
defaults to 30; optional finite `initial_yaw`, default 0) spawns its `name`
model at that pose and publishes a transient-local `~/ready` header only when
`/world/<name>/stats` shows the world paused at sim time zero, before and
after one model with that name and pose is confirmed. A collision, wrong pose
or yaw, nonzero epoch or timeout logs an error and exits 1. Without
`initial_position` the odometry-seeded spawn runs unchanged.
`target_driver` and `match_environment` accept `deterministic_epoch_zero`
too: each starts its timer only on an observed zero `/clock`, then latches
`~/ready`.
Shots are the ones the firmware fires, each falling under gravity since the
firmware pitches up for it. All three stages use the robot's no-patrol
`point_to_cv_target` behavior: last-enemy and hit holds, then a look toward
the enemy starting zone, sent as idle `CV_TARGET` points only while no target
state is fresh (they never fire; aiming and firing are the MCB's, from the
relayed `TargetState`). Neither the state's confidence nor its detection age stops
the MCB firing: it holds a state until a clear, or for 0.6 s after the last one it
received (`AimControl` in the firmware). The MCB fixture
(`mcb.launch.py`) uses `idle_direction=hold`; the aiming benches do not run
`point_to_cv_target`. Reacquisition and moving hit rates still vary (ROADMAP T17).
The
[2026-10-11 hosted-firmware run](docs/match-check-2026-10-11.md) records all
cells/segments, checker verdicts and comparison with the previous status.

| Stage | Test | What it scores |
|---|---|---|
| `mcb_parked` (default) | `test/e2e/e2e_suite.cpp` | firmware ingress from team start, then our robot parked against `target_driver`; one test per speed and path, plus detection disappearance |
| `mcb_drive` | `test/e2e/e2e_suite.cpp` | our robot drives spawn to center against one red sentry |
| `mcb_match` | `test/e2e/e2e_suite.cpp` | the 2v2 center fight with ballistic shots and HP |
| `mcb_route` | `test/e2e/route_suite.cpp` | [nav_pkg's route](#field-route-mcb_route) alone over two games |

`mcb_parked`'s field-safe paths are separate from the gz-free aiming bench:
relative to the settled shooter (near (0.6, -1.8)), lateral at y=-1.3 with
x ±1.9 m, radial y=-0.9 to -1.7 m, diagonal centered at (0, -1.3), half-length 0.65 m.
Mesh regression checks include
a 0.40 m robot footprint. Short paths brake before reaching high requested
speeds; labels are speed limits. Each cell fails on zero firmware shots or
a hit rate under its floor. Shots `CVTarget.fire` asks for are logged
beside. `firmware_fixes` is deprecated; the hosted build runs this
checkout's code without overlays.

Stages default to board execution: follow the [Type C build](#type-c-board-execution-with-renode)
first, or pass `backend:=hosted` after the [hosted build](#mcb-emulator).

```bash
ros2 launch sim e2e.launch.py                                 # mcb_parked, 12 motion cells + disappearance
ros2 launch sim e2e.launch.py speeds:='0 2' paths:=lateral duration:=15
ros2 launch sim e2e.launch.py run_tests:=false target_speed:=2.0 target_spin_hz:=1.5
```

The suite launches its own stack. Stack arguments such as `firmware_binary`,
`foxglove` and `referee_hud` are passed on to it. Arguments it cannot honour
(`target_speed`, `uart_baud` and the rest of `REFUSED_ARGS` in
[`e2e.launch.py`](launch/e2e.launch.py)) fail the launch unless `run_tests:=false`.

`mcb_parked`'s test-owned stack brings up a parked, non-spinning opponent
and arms firmware `AutoDriveCommand` through the modeled remote after
localization bring-up and three stationary sim seconds, with aim/fire disabled.
It waits for truth within 1 m
of field center and translation below 0.08 m/s for one sim second (120 sim
seconds maximum), selects remote MID to park, and lets the chassis settle
for three seconds. `ingress.jsonl` records position and translation speed.
The settled truth xy translates the original target paths, retaining their
-y orientation and shooter-to-target geometry despite firmware arrival tolerance.
It then enables aim/fire and waits for a valid `/cv/target_state` before the
first cell
(non-firing idle frames keep `/cv/target` fresh without one). Starting it at
the launch's moving defaults left unscored motion dependent on wall-time
bring-up speed. The parked fixture overrides the aimer's `idle_zone` toward
its south-side lane without changing team starts. Driving stages keep the
opposing team's start as their idle look point. The parked scoring gates
and firmware control laws are unchanged.
Each requested cell sets its speed/spin and settles for three sim seconds
before scoring.

The detector feeds selector, tracker, target manager and then the UART bridge,
as in the robot launch. `detector_standin` supplies capture-time confidence on
each panel. Its `hidden_from_s` parameter suppresses detections from that capture
timestamp onward while empty frames and their acknowledgements continue. The
extra `disappears-lateral` cell hides a stationary target during settling,
reveals it at the scoring-window start, then hides it halfway through the
window; Gazebo truth remains available to adjudicate shots. The detector
lockstep group waits for the manager's input-frame `frame_ack`, including
held-model refreshes, clears and suppressed sends. The manager waits for the
bridge queue handoff before acknowledging; the coordinator then flushes that
queue and waits for `sim_tx_flushed`. Tracker TF-drop none marks remain an
alternative when the tracker publishes no state for the manager to consume.

Parked shot and state rows carry the cell's `lifecycle` metrics: scoring-window
start, disappearance boundary, time to first physical chamber exit from that
start (null if none), total physical shots, and exits at or after disappearance
(null for cells without disappearance), with the last of those exits' delay. The
disappearance cell fails unless it fired before the target was hidden and its
last exit came within 0.80 s after: 0.55 s of confidence decay plus the feed.
Counts use exit stamps, independently
of delayed shot adjudication. `scores.jsonl` retains these metrics even when no
shots or valid states exist. Parked shot rows are written after the window drains
so they contain final counts. Time to first shot starts after settling; only
the disappearance cell begins that window with fresh target acquisition.

`shots.jsonl` in `log_dir` (`/tmp/e2e_test_logs`) records each shot's miss, and
with `backend:=hosted` the gimbal's error off its setpoint
(`gimbal_yaw_error_deg`, `gimbal_pitch_error_deg`). `mcb_match` also
[splits the miss](#shot-miss-breakdown). Each case prints TargetState's centre, velocity and spin error against
truth. `pytest_args:='--e2e-spin 0'` holds the spin for every cell.
Each shot record also has `panel_right_m` and `panel_up_m`: where it crossed
the scored panel's plane, from the face centre, right as the shooter sees it
and up the canted face. Ballistic `mcb_drive`/`mcb_match` records take the
nearest front-side crossing of any panel along the flight (`crossing_panel`),
so near misses show their side too.
`states.jsonl` records stamped TargetState errors by case. `mcb_parked` shot
and state records also include head-TF errors against gz truth; the map-localization
errors are in `poses.jsonl`. The localization error is `map->root` truth error;
`navigation_error_m` is the `nav_odom->root` xy truth error at the same stamp.
`odom_disagreement_m` compares raw MCB POSE with TF
`odom->root` at that POSE's stamp. That agreement is what a hit depends on;
the aiming path uses raw `odom` and bypasses both navigation corrections.
Missing
stamped TF is reported as unavailable; latest TF is never substituted to
calculate these errors. `ros2 run sim compare_runs LOG_DIR_A LOG_DIR_B`
prints the first record where two runs' logs diverge. It compares JSON object
records in `shots.jsonl`, `states.jsonl`, `poses.jsonl` and `route.jsonl`.
Files absent on both sides are reported as unexamined; empty optional files
are allowed when another shared file contains usable records. Missing counterparts,
malformed records, missing object fields and unequal record sequences fail.
Each record needs a finite numeric stamp (`t`, or `t_fire` for CV shots)
and its core payload: boolean `hit` for shots; boolean `valid`, finite
`centre_xy_m` and three finite `vel_err` components for states; two finite
`truth_xy` components for poses/routes. Extra fields and null optional
diagnostics (such as unavailable stamped TF) are preserved. Empty objects,
metadata-only records and invalid core types fail even alongside valid streams.
No shared usable records also fails, including two empty directories or empty logs.
A comparison pass describes only the available traces; it does not establish
scored-stage completion or replace the suite and native log-checker gates.
`poses.jsonl` samples head-TF and localization at 20 Hz even when tracking
is lost and no shots fire. Every parked cell requires at least 95% finite
stamped map-localization samples, p95 error at most 0.15 m and maximum error
at most 0.20 m against gz truth. `parking.jsonl` records coverage and errors
alongside chassis displacement. Bring-up waits until `map->root` exists
(not that it has converged) before any parked scoring. `real_time_factor` reaches the test-owned stack;
use `real_time_factor:=1` for a paced control against the unthrottled default.
The E2E wait checks clock progress: `Scorer::kStallWallS` (90) wall seconds without
a new harness tick fails, longer than the coordinator's own 60 s guard so that its
message comes first. A window has no total wall budget, so deliberately slow
controls still score in full.

- `opponent_driver` spawns `opponent_0`, a `sentry_v2` with no sensors,
  gravity or contacts. `mcb_match` draws it with the CAD visuals and its
  [team look](#team-look); the other stages draw its collision shapes. The MCB
  stages run no depth camera; with one on, the CAD visuals once cost RTF 1.10
  to 0.61.
- Its `OpponentMover` gz system (`src/opponent_mover.cpp`) sets its pose
  every physics step from `target_driver`'s path, bridged to
  `/model/opponent_0/path`. VelocityControl moved only the robot
  `sim.launch.py` spawns, and teleporting from Python jumped 4-36 cm.
- `detector_standin` (`src/detector_standin.cpp`) publishes
  `/cv/panel_detections` at 60 Hz of sim time, stamped with the tick, as
  `roi_depth_node` would: every panel that faces the camera within
  72.5 deg and whose centre lands in the D435's 640x480 image (horizontal
  FOV 1.5184, 10 m), its true centre and corners in `camera`. No
  occlusion. `noise_depth_range_coeff` and `noise_lateral_rad` add
  `cv_target_emulator`'s ray noise, 0 by default. Truth is gz's
  `/model/<name>/pose` at the tick; panel and camera offsets come from
  the URDF.
- Our team comes from the MCB emulator's `REF_SYS`, as on the robot.

`sim.launch.py` and every test launch can start a Foxglove bridge on port 8765
(`foxglove:=true`, default `$THORNBOTS_FOXGLOVE` or off). To run one next to
anything else:

```bash
ros2 launch sim foxglove.launch.py   # port:=8765
```

In Foxglove (desktop or browser, any OS), choose "Open connection", then
"Foxglove WebSocket", then `ws://<this host's tailscale IP>:8765`. It sees
every topic in the container's DDS domain, and sends only the ones a panel
subscribes to, so leave image panels closed over a slow link.

`remote_dds:=` (default `$THORNBOTS_REMOTE_DDS` or off) is the DDS counterpart.
Off keeps DDS on the machine (thornbots_pkg's loopback `fastdds_local.xml`, no
discovery range, loopback-only UDP-only twins; not the `LOCALHOST` range, under which
a 21-node stack timed out its first lockstep hold); on restores the container profile with the robots' Tailscale
peers, for cross-machine tests. See `sim/dds_switch.py` and
[thornbots_pkg](../thornbots_pkg/README.md#remote-dds-and-foxglove).

A fresh Foxglove 3D panel shows none of our displays. `foxglove/` mirrors the
displays, fixed frames and Orbit views of the top-level `rviz/` presets.
Import `config.json` for the regular sim view, or `estimation.json` and
`cv_target.json` for the CV benches, from the layout menu's "Import from file".
The localization recording uses its own top-down preset in `rviz/recording/`.
After editing a top-level RViz preset, regenerate the layouts:

```bash
ros2 run sim rviz_to_foxglove --package-dir src/sim  # --check: exit 1 if stale
```

`sim.launch.py` starts gz, spawns the robot, bridges its lidar, joint, odometry,
camera and head-command topics to ROS, and runs `pose_emulator`, which
publishes `/dji_serial_bridge/pose` the way the Type-C board does. It runs no
`robot_state_publisher`, so TF comes from `thornbots_pkg`'s `auto.launch.py`.
`/sim/raw_odom` and `/sim/raw_joint_states` are ground truth that real hardware
doesn't have; only sim and its tests should read them.

## Record an E2E demo

[Mac recording evidence](docs/e2e-video-2026-10-13.md).

The E2E GUI pairs scene-only gz views with field-fixed RViz views.
The [drive and match view](rviz/e2e.rviz) frames the arena and draws the
sentry's driven route in blue. The [parked view](rviz/e2e-parked.rviz) frames
the scoring area near the central wall. The sentry model uses ROS TF. Blue
and red cylindrical markers show the other robots' Gazebo poses. Both views
show lidar, the saved map, tracked armor, and the cyan aim point and ray.
Gazebo draws the [combat visuals](#combat-visuals). The camera targets
`map` while RViz draws the sentry in `odom` so pose updates can use the
direct raw transform.

The GUI-only `e2e_map_view` publishes each changed map on `/sim/e2e/map`.
Its transient-local publisher retains the current map for new viewers.
The read-only map service provides a fallback during startup. The mirror
and RViz use the existing Thornbots UDP profile for map delivery.
The aim ray connects the current muzzle TF to the held aim point. The
[chassis-yaw wire limitation](../ros2_dji_serial_bridge/UART_PROTOCOL.md#proposed-pose-chassis-yaw)
applies to RViz body orientation; gz shows physical chassis spin.

## Record a suite video

From a built and sourced workspace in the ROS container, use an idle
`ROS_DOMAIN_ID` and `GZ_PARTITION`. Install `ffmpeg`, `wmctrl`, `xdotool`,
`x11-utils`, and `python3-pil` (Pillow 10.1 or newer). Capture uses the workspace's ROS
Python environment and needs `xvfb` and `openbox` when no display is available.
With an existing 1920×1080 X11 display and window manager, capture records the
entire desktop. Use a fresh directory for each take.

```sh
python3 src/sim/tools/record_e2e.py capture ekf /tmp/ekf-take
python3 src/sim/tools/record_e2e.py render /tmp/ekf-take /tmp/ekf.mp4 --pr-clip
```

Capture accepts every [suite runner](#run-the-tests) suite and forwards
`name:=value` launch arguments, for example `scenario:=odom_stuck` for
`localization_drift`. For the MCB stages, build the selected firmware backend
as described in [MCB emulator](#mcb-emulator). Capture shows RViz for aim and
tracking. Localization, EKF and the MCB stages tile RViz left and Gazebo right,
with the Gazebo view under the [follow camera](#follow-camera) (`--camera preset`
keeps the fixed preset view instead). The default capture pace is `real_time_factor:=1.0` for aim and
tracking and `0.5` for the other suites. The take directory keeps the desktop
video, clock samples, launch logs and [run summary](#run-summary). Capture
and render both use the summary verdict. Render requires PASS.

Rendering writes a 1080p H.264 MP4 and a JSON sidecar. It uses recorded
`/clock` samples to play at 1× sim time, trimming to the suite's scored
intervals where available and cutting jumps in the simulation clock. The
banner shows the suite verdict, absolute sim time and available cell or
segment labels. Match videos also show run-wide Sentry referee credits per
scored shot from the summary. Use `--start` and `--end` with absolute sim
seconds to choose a window. `--gz-zoom` crops the MCB Gazebo pane of
`--camera preset` takes; follow-camera takes are already framed at native
resolution and need no zoom.
`--pr-clip` also writes a 960×540
`<output-stem>-pr.mp4` with up to 30 seconds of the render, under 10 MB.

### Follow camera

`src/gui/FollowCamera.cpp` is a gz GUI plugin in each recording preset
(`rviz/*-gz.config`). It stays idle until `/gui/follow_camera`
(`gz.msgs.Boolean`) enables it; the recorder does so once the windows are
placed. It then moves the 3D view's own camera, so the pane is rendered at its
on-screen size rather than cropped from a wide shot, and it costs no extra
render pass. The camera keeps the preset's world yaw and pitch, aims midway
between our robot (`<robot>`, default `sentry`) and the nearest listed
`<target>` within `max_span`, and backs off until both fit, never closer than
`min_width` metres across. A new target must be a quarter nearer to take over.
Motion is a critically damped spring stepped in sim time from `/world/field/clock`
with robot-velocity feed-forward (`include/sim/follow_camera.hpp`), so it does
not lag a steadily driving robot and repeats with the sim, not the wall clock.
Every `Settings` field can be set as a child element of the plugin.

## Notes

These notes explain why the code looks the way it does, so the in-code
comments can stay short. Each heading names a file.

### The world frame

The gz world is the field frame (REP-105, (0, 0) at the field centre, x
along the 12 m toward blue's base). Raw `odom` has the same axes but its
origin is the robot's boot position; it is not field-centred. Team initialization
seeds field-centred ROS navigation; the first absolute RELOCALIZE brings the
MCB's navigation coordinates into that frame. Saved field maps use the world frame; blank-map SLAM starts its
`map` at (0, 0) at boot, including when spawned at a team start.
The default field is the ARCC Season 2 (2026-27) 3v3 Battlefield
(E27 §3.2): `world/model.config` names its SDF, `ARCC_S2_3v3.sdf`, and is the
one place to change the default field. Every field SDF names its world `field`,
so gz services and topics (`sim/field.py`, `include/sim/field.hpp`) never change
with it. Those two files also hold the team starts and localization loop centre.
`world/arcc_s2_3v3/cad/arcc_3v3_field.py` (build123d) generates both the named
STEP assembly for Onshape and the gz meshes, already in the field frame;
[`NOTES.md`](world/arcc_s2_3v3/cad/NOTES.md) lists every dimension read off the
drawing or estimated. `collision.stl` (748 triangles) is static structure only;
tape, Bumpy Road tiles/ribs (2.5 + 1.2 mm) and the placeholder zig-zag pole are
visual-only, and the movable objectives are not in gz. The lidar renders
visuals, so it sees the pole but not the absent objectives. Collision bounds are
x = ±6.37 m, y = ±4.37 m (floor plate), z = -0.02..1.406 m (Central Wall panel).

Geometry that shapes the routes (red side; blue mirrors x): the Central Wall
base spans x = ±0.085, y = -1.638..1.362 m, so the field centre is inside it;
the 0.42 m Central and 0.30 m Side Limbo Bars stop the 0.52 m sentry; and the
Starting Zone (x = -6..-4.5, y = -4..-2) opens through a nominal 0.915 m gap at
x = -4 between the Side Wall's near face (y = -0.085) and the Side High Ground
(y < -1, 0.21/0.41 m). At the route lane y = -0.635, the sentry's 0.84 m spin sweep overlaps the
high ground, so routes cross square
(`test_match_routes`).
The 2026 ARCC field (`ARCC_Field_2026.sdf` and its Onshape export) is retired;
E27 forbids reusing its geometry. `Spooky_Scrim_2v2.sdf` remains selectable with
`world:=`; the robot then spawns on that field's blue pad, (3.692, 0), unless `x:=`
and `y:=` say otherwise (`OTHER_BLUE_STARTS` in [`field.py`](sim/field.py)). The bringup's
team starts are the Season 2 field's: pass `blue_start_x:=3.692 blue_start_y:=0.0` to
`auto.launch.py` there.

World-coordinate spawns, drift loops, actors and map-sweep grids keep their
field-frame coordinates. Both teams boot facing +y (field yaw π/2,
`auto_explore.SPAWN_YAW`); red starts at (-5.25, -3.0), blue at (5.25, -3.0),
the Starting Zone centres.
The ROS `root` remains heading-fixed at yaw zero. Both raw MCB POSE and
`pose_emulator` start at (0, 0); displacement and velocity retain the field
axes with no team rotation. RELOCALIZE changes only the MCB navigation offset,
which starts at zero. Autonomous navigation driving waits for that first
absolute fix; aiming continues to use raw odometry. AMCL waits for a valid MCB
REF_SYS team before it is constructed and seeded, including in simulation.
The pose-only fixture supplies no referee data: its caller must supply a
valid fixture REF_SYS when testing AMCL.

All MCB E2E stages, including the parked diagnostic, spawn at blue's field
start so referee-based AMCL seeding matches the world. The robot stack's
[waypoint navigation](../nav_pkg/README.md) ends at its pipes point (0, -2.4)
and sim's scripted `sentry` route at the centre point (0.6, -1.8), both south
of the Central Wall's tip; the centre fight zone is |x| < 1.8,
|y + 2.3| < 1.0 (`match_scenario.hpp`). The parked diagnostic settles within
1 m of the centre point, then translates its -y target paths with the settled
shooter into the open floor south of it.
The [parked ingress verification](docs/mcb-parked-ingress-2026-10-31.md)
compares repeated hosted cells with the nightly baseline and records the board attempt.
See the [boot-heading verification](docs/boot-heading-2026-10-30.md) for
hosted firmware, MMM, physics and route test results and limits.
Route-clearance tests and match shot occlusion read every field collision
mesh and transform directly from the default SDF through `combat::load_field`.
Routes are checked square (0.32 m half-width) while driven without spin and
with the 0.42 m spin radius where they spin.
For the canonical occupancy map derived from the collision geometry at nominal
lidar height, see [saved map](../sentry_localization/README.md#saved-map).
Use mapping mode from a blank map for new-field SLAM validation (no pose graph ships).
Dated measurements before 2026-11-01 (for example the
[2026-10-19 integration measurements](docs/real-field-2026-10-19.md)) used the
retired 2026 field.

### SAPIEN: tried, not adopted

gz remains the engine. See the [retired SAPIEN trial](docs/simulation-history-2026-11-02.md#sapien-trial).

### urdf/sentry_v2: the team's low-resolution CAD

The model uses the team's **2026-10-26 low-resolution CAD** (`sentry_low_res_model`,
an Onshape URDF export of 67 links) for the chassis visual, yaw/pitch visuals and
collision hulls, sensor/muzzle frames, head joint origins and armor faces. It was
imported once into `urdf/sentry_v2/`; there is no generator, so edit the URDF and
meshes directly when the CAD changes. `thornbots_pkg` carries matching visual
assets and TF geometry, and `test_cv_bench.cpp` checks the two agree. See
[robot geometry](../thornbots_pkg/README.md#robot-geometry) for frame conventions.

The yaw bearing is centred on the chassis axis; zero pitch points the gun
horizontally along +x, and the origin is on the ground under the chassis centre.
`camera` is the apex of the CAD's **RGB** FOV cone, 44 mm left of the IR cone,
because `/cv/panel_detections` are deprojected with the colour intrinsics. Before
2026-10-29 it sat on the D435 centre or IR apex, so real-robot aim points landed
right of the panels; the sim hid this because its detector shared the frame.
`muzzle` is on the pitch axis at the bore, 1.9 mm left of the yaw axis. `lidar`
uses the restored upright mount defaults ([lidar filter](../thornbots_pkg/README.md#lidar_self_filter)).
The sim sensor does not see the head mesh.

Joint and link names (`root`, `body`, `head`, `head_pitch`, `lidar`, `camera`,
`muzzle`, `headlink`, `headpitch`) are stable; `headlink` turns about +z, CCW
like the MCB's `head_yaw`. Each `armor_i` frame sits at its face centre with +x
along the outward normal and +y horizontal, carrying a 135 x 125 mm box (the
Small Armor Module) 3 mm deep as visual and collision; normals are 15 deg up,
indices follow CCW bearing from +x and even indices are the lower pair.

The CAD's 103.8847 mm lower-edge spread exceeds the 100 mm stagger limit
([armor rules](https://github.com/Thornbots/thornbots_workspace/blob/428b294/docs/ARCC_2026_SENTRY_CONTEXT.md#armor-geometry-and-building-limits)).
Accepted on 2026-10-26 as a mechanical deviation with no material CV impact,
`UrdfConstants.ArmorRules` pins a temporary 0.104 m bound; restore 0.100 m after
the plates are corrected.

Not from the CAD: mass/inertia (the export's gram-scale values are not
credible), chassis collision, wheels and suspension (travel +-2 cm, 2200 N/m
per corner, damping), pitch limits (+-0.6 rad), controllers, plugins and topics
remain the earlier approximations. The two
[odometry pods](../thornbots_pkg/README.md#odometry-pods) are omitted.

`sentry_v2.urdf.xacro` wraps the URDF for gz: colours, the lidar and camera
sensors and the plugins.

### Team look

The [four-robot match](#four-robot-center-fight-mcb_match) dresses the sentry
model with `team:=red|blue` and `role:=sentry|standard` to approximate the ARCC
BS27 visuals ([game context](../docs/ARCC_2026_SENTRY_CONTEXT.md#armor-geometry-and-building-limits)).

| BS27 feature | Sim model |
| --- | --- |
| Armor face screen (§2.1.4) | A white role sticker on black. The build generates face textures from the [DJI sticker art](urdf/sentry_v2/textures/SOURCE.md), with a number fallback (7 for Sentry, 3 for Standard). |
| Armor side light strips | An emissive team-colour strip along each side of each armor panel. |
| Light Indicator (S102, S116) | A 285 mm bar fixed to the top rear of the chassis, clear of the gimbal sweep. Ten segments show referee HP in Gazebo, with an auxiliary light at each end. |
| Matte team-colour shell (S34–S35) | The shell uses a darker team shade with zero specular reflection. |

At 0 HP, the armor, strips and Light Indicator go dark. The strips and
indicator add fixed visual-only links. Masses, inertias and collisions are
unchanged. The lidar scans above the new visuals except where
[noted](#which-robots-the-lidar-sees).

### sentry_v2.urdf.xacro: motion model

Noise, gimbal dynamics, suspension and spawn coordinates remain estimates.

Gravity and collision are on. `VelocityControl` sets the chassis's whole
twist every step: planar velocity from `/cmd_vel`, zero angular velocity (a
hard yaw lock) and zero vertical velocity. The chassis settles onto its
sprung carriers (2200 N/m each) at about 1 cm/s and can't bounce. The wheels
are zero-friction spheres that ride along instead of fighting the commanded
velocity.

The head's PID keeps p 75 but raises d to 2.1 (yaw) and 1.2 (pitch), sized for
the real gimbal's inertia, about 0.031 and 0.009 kg m^2. The old model's
d 0.125 was tuned for a gram-scale head.

Measured on a real-time run: the chassis rests at z -1.0 cm. Over five laps of
the 3 m square at 4 m/s it rode at z -1.2 to -1.8 cm with roll and pitch under
0.2 deg. It picked up about 1 deg of yaw in the first lap's hard corners and
kept it (0.97 deg, then 0.89 deg by the end): the head's reaction torque during
instant 4 m/s velocity steps gets past the yaw lock. The real robot is expected
to drift 1-5 deg in yaw as well; for now the whole stack assumes a fixed
heading.

### Which robots the lidar sees

The lidar sees opponents and allies, not our own model. The `gpu_lidar` has
`visibility_mask=0x01` and renders a visual only when `mask & visibility_flags`
is nonzero:

- **Our own model** (`sentry.urdf.xacro`, and `sentry_v2.urdf.xacro` with
  `opponent:=false`): every visual has `0xFFFFFFFE`, so it is hidden.
- **Opponents and allies** (`sentry_v2.urdf.xacro opponent:=true`): `0xFFFFFFFF`,
  as sdformat gives the field by default. The scan plane is 0.369 m up and cuts
  their heads, 0.18-0.39 m wide by direction. The chassis CAD stays 6 cm below it.
- **Opponents drawn with collision shapes** (every stage but `mcb_match`): the head
  hull is 0.19-0.39 m wide there. The chassis hull reaches within 1 cm of the plane,
  so `opponent_driver` hides it from the lidar rather than let a tilt show it.

`test_lidar_visibility` checks the flags, the hidden hull and the section. The cameras have no
mask and see every robot.

Both models use the angle-compensated A2M8 grid [below](#lidar-format-and-model-limits).
The [self-visibility trial](docs/simulation-history-2026-11-02.md#lidar-self-visibility-trial) records why self-rendering is excluded.

Hardware is the reason to prefer it: the real RPLIDAR's scanning disk sits
clear of the chassis, and only the head's own footprint blocks it.
`lidar_self_filter` models exactly that, in the one place that also runs on
the robot. Its scan-frame sector uses the Oct 26 robot measurement
([filter and evidence](../thornbots_pkg/README.md#lidar_self_filter)).
The spawned `sentry_v2` lidar joint matches the hardware TF's CAD translation
and measured scan-zero yaw; the sensor attaches to that joint, with no extra
sensor pose. The legacy `sentry` model retains its historical frame convention.

### Lidar format and model limits

Both robot models match the sentry's RPLIDAR A2M8 with
`angle_compensate:=true`: 720 fixed samples, inclusive -pi/+pi endpoints
(2pi/719 = 0.5007 degrees), 11.2 Hz, 0.05–12 m and frame `lidar`.
Keep the symmetric endpoints: rf2o derives bearings from the FOV around
zero, ignoring `angle_min`, and refuses an off-centre 0–2pi grid.
The Gazebo bridge feeds `/sim/scan`; sim's `lidar_scan` adapter supplies
`/scan_raw`, then the shared `thornbots_pkg` self-filter publishes `/scan`.
The adapter preserves the capture stamp, grid and intensities. It fills
`scan_time` from successive capture stamps (nominal 1/11.2 s at startup,
a reset or a missed frame) and `time_increment = scan_time / (N-1)`, as the
hardware driver does. Nonfinite and out-of-range returns become positive
infinity; finite boundary returns remain valid. This deliberately follows
the hardware missing-return convention, collapsing REP 117's distinct
`-inf` (too close) and `NaN` (invalid) sentinels into `+inf`.

Gazebo captures all rays at once: these timing fields describe nominal
rotary acquisition, without rolling motion distortion or the real driver's
roughly one-rotation delivery latency. Intensities are Gazebo values, not
calibrated RPLIDAR quality. Gaussian noise remains constant 0.01 m rather
than a measured range/material-dependent error model. Visual geometry and
the shared head blind sector determine no-return coverage; the real field's
38–44% infinity fraction includes material/geometry losses that Gazebo does
not model. No random dropout is added to force that fraction.

### Localization drift suite

Integration suite for `sentry_localization`'s drift and jerk correction
against the pose emulator's noise model. The current tree keeps raw MCB POSE
on `/odom` and `odom->root`; localization corrections are `map->nav_odom`,
and the fused navigation pose is measured through `nav_odom->root`. TF is
`map->nav_odom->odom->root`; see [the owning frame design](../thornbots_pkg/README.md#pose_translator).
The suite's backend axis is `--backend slam/mapping/amcl/none` (map-edge
owner) and `--use-rf2o` (whether scan matching informs the fused navigation
pose). For each scenario it resets the shared sim, launches the
robot stack, drives, samples the correction TF, asserts, and stops the robot
stack. The sim itself stops after the last scenario.

`test/localization/localization_suite.cpp` holds stack lifecycle (`run_stack`),
driving (`drive`) and the scenarios, with one parametrized `TEST_P` per
scenario; `Scenario`'s `details` go into the assertion message instead of
GTest's capture. The harness
launches the sim and each scenario's robot stack as trees in their own process
groups and won't attach to a running stack. The stack gets SIGINT if GTest dies, so a killed
run still tears it down; `sim::check_no_orphans` runs before and after the
suite.

`run_stack` picks the current navigation transform to measure:

| Backend | Edge | Gate |
| --- | --- | --- |
| `slam` | `map->nav_odom` | distance since last scan (`minimum_travel_distance`) |
| `mapping` | `map->nav_odom` | as `slam`, on a map it builds from blank |
| `amcl` | `map->nav_odom` | `update_min_d`/`update_min_a` |
| `none` | `nav_odom->root` pose | no map node; fused navigation pose, with raw `/odom` as the pod odometry baseline |

`--use-rf2o` changes the fused navigation pose and leaves `map->nav_odom`
alone. The [historical measurements](docs/simulation-history-2026-11-02.md#mapping-backend-measurements) retain frame names from the previous architecture.

`mapping` starts slam_toolbox on a blank map (`load_map:=false`) at map (0, 0).
This suite spawns mapping/none at the loop centre. It subtracts that spawn from
`/sim/raw_odom` truth for mapping only: `none` reports field coordinates, since
the launch makes the loop centre its team start. Every scenario but
`jerk_with_motion` fails if the estimate starts more than 0.25 m from truth. Its AMCL fixture spawns at blue's field start and publishes an
explicit valid blue REF_SYS; it does not bypass the production team gate. `baseline` and
`odom_stuck` watch `map->nav_odom`; the others also gate `map->root` against
`/sim/raw_odom`. Each
scenario's stack builds a fresh map: nothing carries between scenarios.
`odom_stuck` drives two mapping laps first.

After AMCL's seeded navigation TF and valid scans are available, the fixture
drives the surveyed blue `sentry` ingress from
[`match_scenario.cpp`](src/match_scenario.cpp) and then to the loop centre.
Truth-feedback velocity commands must reach every waypoint within 0.03 m;
a blocked ingress fails the scenario. Noise and slip injection begin only
after arrival, with the boot-relative odometry origin preserved. Scenario
reference poses are captured afterward, so the original loop, box and actor
geometry and acceptance thresholds still apply. This setup also runs with
`restart_sim:=true`.

Under `none`, `nav_odom->root` is the robot's own position, so its change says
nothing about error. `noise_correction` and the four cornering-loop scenarios
score `nav_odom->root`'s distance from `/sim/raw_odom` there instead, against the
same thresholds. `jerk_with_motion` is skipped for `none`: `ekf_node` fuses
`/odom` velocity only (`odom0_config`), with no travel gate, so neither
expectation is defined. With no map to miss a feature from, `drift_correction`
and `drift_correction_obstacle` should read about the same under `none`, and
so should `moving_obstacles`.

Historical [no-map and AMCL slip measurements](docs/simulation-history-2026-11-02.md#no-map-and-amcl-slip-measurements) compare those backends; they do not validate the current tree.

#### Scenarios

The suite runs them in this order.

1. `baseline` (noise off) asserts the correction TF settles and stays stable,
   with no ERROR in any log. See [previous-map measurements](docs/simulation-history-2026-11-02.md#previous-saved-map-alignment);
   A growing offset would be a real problem.
2. `noise_correction` drives the loop square under drift and jitter (slip 0.02,
   no jerks) for a fixed 30s. The second half's samples
   must stay under 2x the first half's max, and ground-truth error under
   `kMaxDelta`. The window doesn't exit early, so
   a stalled TF can't cause an open-ended drive.
3. `drift_correction` drives the same square, no obstacle. The hard
   reversals at 4.0 m/s (20 m/s^2 ramps) build dead-reckoning error faster
   than the scan-match gate follows, and the wobble is the backend
   correcting it at each dwell. Both `map->root`'s error against
   `/sim/raw_odom` and the correction's own movement must stay under
   `kMaxDelta`: a backend that stopped correcting moves by nothing.
4. `drift_correction_obstacle` adds a static box at the loop centre
   mid-scenario, absent from the world and the map. It shares driving and
   threshold with `drift_correction`, so comparing the two isolates the
   obstacle. A pass here means nothing if `drift_correction` failed.
5. `moving_obstacles` drives the same square while `actor_driver` walks three
   unmapped boxes across its -x, +y and +x edges at 1.0, 2.0 and 0.5
   m/s. It scores like `drift_correction`. It also fails if
   `actor_driver` dies mid-loop. The actor-cell check was never finished.
6. `real_accel` drives the `drift_correction` square with every leg ramped
   at 1.2 m/s^2 (close to the real chassis) instead of `--drive-accel`
   (default 20), so a 2 m side peaks near 1.5 m/s. Same metric and
   threshold as `drift_correction`.
7. `jerk_with_motion` (mapping/amcl) models a collision impulse. Each trial fires
   `trigger_jerk`, drives one leg to the next corner, dwells 1.0 s, then requires
   `map->root` within 0.7x the applied jerk of ground truth (at least 0.22 m,
   at most `kMaxDelta`; `jerk_limit()`), so 0.3 of it is corrected. Jerks (stddev 0.24) are biased toward
   the loop centre so they don't push the robot into nearby walls, and the leg
   ends at the loop's fixed corner whatever the jerk was. Each trial logs the
   chassis's largest tilt, its smallest gap to a wall and `WALL CONTACT` under 1 cm;
   these are diagnostics, not limits. Eight
   trials share one stack (relaunching costs 15-20s each) and all must pass.
   A closing lap follows.
8. `odom_stuck` models a dead encoder: `trigger_odom_stuck` pins `/dji_serial_bridge/pose` x/y
   and velocity at zero with fresh timestamps. It checks liveness only, since
   there is no valid odometry to bound drift against: the backend keeps
   publishing poses and pairwise TF spread exceeds 1cm.
   Passing this liveness check does not establish recovered localization.
   See [frozen-odometry measurements](docs/simulation-history-2026-11-02.md#frozen-odometry-measurements) for the failures and rejected treatment.
   The scenario logs true chassis and head yaw ranges at the end.

9. `scan_degraded` is the one scenario that breaks rf2o instead of `/odom`.
   After one lap of the cornering loop at 0.15 slip it sets
   `lidar_self_filter`'s blind sector to 300 deg for two legs, leaving a 60
   deg arc (a robot parked against the lidar), then restores it for two more
   laps. It scores ground-truth error of `parent->root` against
   `/sim/raw_odom` after every leg, and logs `/scan_odom/quality`'s grades
   per phase. The blackout legs pass under 0.5 m, the rest under `kMaxDelta`
   (0.4 m). See [blackout measurements](docs/simulation-history-2026-11-02.md#scan-blackout-measurements) for the earlier threshold comparison.

10. `parked_push` drives to the northern straight's midpoint with healthy
   wheel odometry, then sets `odom_slip_ratio` 1, so `/odom` reads still
   whatever the chassis does: a robot shoved with its wheels held. This
   fixes the small-motion fixture to a straight section of the Season 2
   field's loop; centimetre-scale scan drift at the loop centre remains a
   known limitation. After 20 s
   parked it commands 1 cm/s for 4 s, then holds 5 s. It passes when truth
   moved 0.025-0.05 m and `parent->root` moved within 0.015 m of it.
   With rf2o enabled, `/scan_odom` must also track the displacement within
   0.015 m and report successful scan increments with no failed grades during
   the shove and settling interval. It guards rf2o's
   [reference scans](../rf2o_laser_odometry/README.md), which anchor a
   parked pose, against hiding motion under their drop distance.
   [Parked-push measurements and removed checks](docs/simulation-history-2026-11-02.md#parked-push-and-removed-checks) record the historical calibration.

`long_park_patrol` is an additional **opt-in** rf2o regression, leaving the
standard ten scenarios unchanged. Run it in the container after building:

```bash
src/sim/tools/run_suite.sh localization_drift scenario:=long_park_patrol use_rf2o:=true
```

It scores 180 simulated seconds parked with still wheel odometry
(`odom_slip_ratio=1`, noise disabled), then a 3.5 cm/s shove for about
1.143 s (the same commanded +X 4 cm displacement) and 10 s settling interval.
The final shove tick is shortened to preserve that displacement. This stays
below 4 cm/s to exercise slow motion while the wheel prior remains still.
Throughout parking and the shove, a 0.3 m box crosses
back and forth from x=-1.5 to +1.5 m at y=-2 m, at 0.5 m/s, and the head
sweeps sinusoidally through +/-0.8 rad with a 12 s period. These are scripted
match-patrol disturbances, not firmware execution or calibrated patrol rates.
The box uses acknowledged gz pose updates and remains outside the chassis;
the measured head joint must reach alternating +/-0.6 rad extremes at least
20 times, and the box must cross between x<-0.5 and x>+0.5 at least 20 times.

During parking, **every consecutive `/scan_odom` XY step must be <=0.005 m**
and truth must remain within 0.005 m of its starting position. Maximum scan
and localized displacement from the park origin must each stay <=0.03 m.
At least 900
finite, strictly increasing stamped samples must span >=179 s, with no
gap >0.5 s and a fresh endpoint. After the shove, truth must move
0.025-0.05 m; both `/scan_odom` and `parent->root` displacement **vectors**
must miss truth by <0.01 m. Successful scan increments, zero failed quality
grades during parking and the shove/settling interval, a fresh scan endpoint and clean
stack logs are required. A 600 s wall deadline rejects stalled simulated
time. `use_rf2o:=false` fails this scenario explicitly. The suite wrapper
runs the native log checker; retain that output alongside the suite log.


`reboot_while_driving` is the other opt-in regression
(`scenario:=reboot_while_driving use_rf2o:=true`, `amcl` only). At 2 m/s, 0.6 m into a loop leg,
`/pose_emulator/trigger_reboot` silences the MCB pose and restarts it at zero, as an MCB reboot
does: first for 0.3 s, then for 1 s on a fresh stack. The robot finishes six legs, and
`/scan_odom`'s displacement must end within 0.20 m of truth's. That limit comes from rf2o's
synthetic scans (2-3 cm with `reject_odom_steps`, at least 0.25 m without), not from sim runs.
Without `reject_odom_steps` the 0.3 s case ends 4.3-5.0 m off in sim, but the 1 s case still
passes (0.04-0.08 m), so only the shorter one shows the fault. A run whose `/odom` did not go
silent and step over 2 m fails. The map estimate is only logged. Real reboots also lose the
heading; this one keeps it. `/pose_emulator/reset` restores the original odometry origin.

Scenarios 2-8 take liveness from the backend's own output (`/amcl_pose`, or
slam_toolbox's `/pose`): its newest stamp may be at most 3 s old when the
window ends. `/scan` comes from upstream of it, and the last `map->nav_odom`
stays readable after its publisher stops ([`drift_score.hpp`](include/sim/drift_score.hpp)).

#### Geometry and helpers

Every cornering scenario traces `loop_legs()`: a 2 m square centred on
`kLoopCentre` (1.55, -1.0), where the box spawns and scenario driving begins.
On the Season 2 field it lies between the Central Wall (x = 0.085) and blue's
Side High Ground (x = 3, y < -1), partly on the flat Bumpy Road; corners clear
both by 0.45 m centre-to-face (0.11 m past the wheels). No clear 3 m square
fits beside the Central Wall. Each leg is `2 / --speed` seconds (0.5 s at the
4.0 m/s default), and `reposition()` drives to the start corner first.
`actor_driver` gets its default paths translated to the same centre without
scaling: their outer ends must remain beyond its full robot/box clearance from
the loop. Thresholds were calibrated on the former 3 m loop; [loop geometry trials](docs/simulation-history-2026-11-02.md#loop-geometry-trials) record it and why `drive()` closes the loop on truth.
`cornering`, `jerk_with_motion` and `scan_degraded` dwell 1.0s after each leg so scan and TF settle;
nobody has validated 1.0s, so change it if the delta won't get under the
threshold.

`Helper::scans_flowing(10, 60.0)` decides when the stack is ready. slam_toolbox
and amcl publish an identity TF at startup before any scan, so waiting on TF
can start assertions on a cold stack. Once, under load, slam_toolbox registered
2 scans in 30+ seconds.

`jerk_with_motion` parses the applied (dx, dy) from the `Trigger` response
instead of assuming `odom_jerk_stddev`, since one draw can land far under its
stddev and the limit scales with the real one. A reply without them means
the robot was not moved, and fails that trial. The leg's target must not come from
`/sim/raw_odom`: the newest sample can predate the teleport. Until 2026-12-29 it did, which put
the target one jerk outside the loop in 56 of 60 recorded trials and leaned the robot on the
Central Wall ([sim #201](https://github.com/Thornbots/sim/issues/201)).

`drive()` re-aims every tick at the leg's ground-truth endpoint from
`/sim/raw_odom` until within 0.03m. Its ticks, like `spin_for` and every
observe window, count sim seconds; the wall clock only guards against a
stalled `/clock`. A fixed Twist for a
wall-clock duration undershot whenever gz's real-time factor dipped under load;
gating on projected distance fixed undershoot but not lateral drift. Speed is
capped at `dist / 0.1s` so it tapers near the target. At full
4.0 m/s one tick covers 0.4m, which overshot the tolerance and oscillated at
every corner. The safety cap (3x `duration`, at least +5s) logs a warning
when hit.

`spawn_box()` creates a `<static>` box through `sim::gazebo::spawn_model`
(gz-transport) mid-scenario, after the pre-spawn baseline. `start_actor()`
runs `ros2 run sim actor_driver` and waits for its "all 3 actors spawned" log
line. `stop_actor()` runs first in every stack and sim teardown, and the next
`run_stack` removes the `spawned` models from the world.

#### Thresholds

`kMaxDelta` = 0.40 m covers `noise_correction`, the cornering scenarios, the
post-blackout `scan_degraded` legs and the ceiling for `jerk_with_motion`,
whose 0.22 m floor is the error the same scenario shows without jerks (0.214 m at
most over 96 legs, AMCL, 2026-12-25). It fails in most AMCL runs (3 of 10 passed):
a second after the leg a jerk can leave 0.3-0.86 m of error, sometimes more than the
jerk itself, usually corrected in the next one or two legs. See [threshold calibration](docs/simulation-history-2026-11-02.md#threshold-calibration) for the earlier bounds.

`jerk_with_motion`'s 0.3 correction fraction: slam_toolbox plateaus at a
partial correction, typically 40-70% of the jerk, because scan matching
corrects the pose graph incrementally. The 0.3 fraction keeps margin while catching the known-broken
`minimum_travel_distance=0.5` case. The [correction-fraction trial](docs/simulation-history-2026-11-02.md#correction-fraction-trial) records the flake and unvalidated AMCL plateau.

The current jerk stddev is 0.24 (Rayleigh magnitude mean
`stddev * sqrt(pi/2)`, about 30 cm). Each correction step drives one bounded
leg and takes one TF sample; post-drive `correction(5.0)` waits up to 5 s.
See [jerk calibration and bounded sampling](docs/simulation-history-2026-11-02.md#jerk-calibration-and-bounded-sampling) for the changed conditions and earlier failure.

### Pose emulator: odom noise model

Position follows the [boot-relative frame contract](#the-world-frame). Its
noise reset clears drift/slip state while preserving the boot origin.
It sends what the MCB sends: `head_yaw` in the world (gz's joint is relative
to the chassis), velocity in the world (gz's twist is in the chassis frame),
and the chassis's heading as `chassis_yaw`, which the firmware doesn't send
yet. `sentry_v2` picks up ~1 deg of chassis yaw in hard corners; before
2026-09-29 `/dji_serial_bridge/pose` passed the relative joint and chassis-frame velocity
through, so the lidar's TF heading was off by that yaw.

Sim ground truth has no wheel drift, so nothing would exercise `map->nav_odom`
correction. These params add it. Drift and jitter apply only while
`odom_noise_enabled` is true (default false; `sim.launch.py` passes it
through), so their nonzero defaults (0.0005 and 0.001 m) do nothing until
it is set. The other params act on their own:

- `odom_drift_stddev`: random-walk step (m/callback) added to a persistent
  offset.
- `odom_jitter_stddev`: independent per-sample jitter, not accumulated.
- `odom_jerk_stddev`: one-off displacement fired by `~/trigger_jerk`, never
  automatically. The 0.2 default is well above a drift step so the correction
  shows as a jump.
- `odom_jerk_bias_enabled`, `odom_jerk_bias_x/y`: bias the jerk direction
  toward a point, for loops with corners near walls.
- `odom_slip_ratio`: drops a fraction of each metre driven (0.5 means `/dji_serial_bridge/pose`
  moves 0.5m per real metre), like wheels spinning on the "Bumpy Road" zone.
  It grows with distance, where drift grows with time.

`trigger_jerk()` moves the gz robot by a random (dx, dy) and subtracts the
same (dx, dy) from the drift accumulator, starting with the first odometry sample
taken after the move, so `/dji_serial_bridge/pose` doesn't jump. If gz does not confirm
the move, the service answers `success: false` and odometry is left alone. The encoders
never saw the move. The error appears when the next scan match disagrees and
corrects `map->nav_odom`, and that correction is what the jerk tests. Fire one by
hand with
`ros2 service call /pose_emulator/trigger_jerk std_srvs/srv/Trigger`.

### Head slider relay

The gz GUI slider always publishes to `/model/<model>/joint/<joint>/<axis>/cmd_pos`.
ROS can't bridge that name (`parameter_bridge` raises `InvalidTopicNameError`
on the `0` token), so the xacro's controllers listen on a topic without the
axis segment, which `sim.launch.py` bridges as `/head_pan_cmd` and
`/head_pitch_cmd`. `JointPositionController` takes one `<topic>`, so this
relay forwards the slider to it.

The image has no gz-transport Python bindings. The relay reads with a
long-lived `gz topic -e` and writes with a fresh `gz topic -p` per message,
each costing tens of ms of discovery. When one blocking loop did both, slider
ticks queued and the head crawled toward stale positions. Reader and publisher
are now separate threads sharing the latest value, with an `Event` that drops
values arriving mid-publish.

### Auto explore: teleport

Teleport writes the gz world pose through `/world/<world>/set_pose` over
gz-transport. It works because root is a free 6DOF body
with no parent joint. gz only honours a pose write on a link its `FreeGroup`
API sees as free (an older URDF with a prismatic chain ignored it). Each
teleport sets the spawn heading, level. On the old model nothing has collision,
so nothing the robot passes through can spin it up; on `sentry_v2`,
`VelocityControl` zeroes root's angular velocity every step.

Each teleport also fires a `model_only` `WorldReset`, before and after
`set_pose`, to zero the joints. It can't move root, which has no parent joint.
The reset afterwards clears the one-step reaction impulse root's position jump
can put through the body joints. On the old model, root's inflated rotational
inertia damps its own angular velocity.

### actor_driver: moving boxes

`actor_driver` spawns `count` boxes (0.3 x 0.3 x 0.8 m) through
gz's `create` service and walks each back and forth along a segment
(`paths`, four numbers per actor) at `speeds` m/s, calling `set_pose` on
every box each tick. Ticks run on a sim-time timer (`rate_hz`, 10), and each
advances the box by speed times the sim time since the last tick, so a slow
tick makes a longer jump and the actor keeps its speed.

The boxes are free bodies with no collision and gravity off. gz only
honours `set_pose` on a free body (see the Auto explore note), and a
static model is welded to the world. The lidar still sees them, since
`gpu_lidar` renders visuals. The [actor collision-cost trial](docs/simulation-history-2026-11-02.md#actor-collision-cost-trial) records the reason collision is disabled. The robot would drive straight through a box, so the
driver reads `/sim/raw_odom` and keeps every box `robot_radius`
(0.5 m, the barrel's reach) plus the box's half diagonal plus `margin`
(0.3 m) from wherever the robot can be within `lookahead_s` (1 s, or three
tick times if that is longer). That is its velocity swept ahead, plus
`route` ahead of it at `route_speed`: the harness passes the loop's corners
and the suite's `speed`, because the robot dwells stopped at each corner and its
velocity alone says nothing about the next leg. A blocked box steps to the
nearest clear spot on its path, forward or back.

The default paths cross the -x, +y and +x edges. On the original 3 m loop
their inner ends are clear; on the 2 m loop their outer ends provide the
refuge instead. Shrinking those paths with the loop leaves no spawn point
satisfying the unchanged 1.01 m clearance. `closest box` logs the nearest
box-centre distance. See the [actor avoidance trial](docs/simulation-history-2026-11-02.md#actor-avoidance-trial) for the earlier collision.

Moves go through `sim.launch.py`'s `set_pose_bridge`, gz's `set_pose` as a
ROS `SetEntityPose` service, one async call per box per tick. See the [actor transport trial](docs/simulation-history-2026-11-02.md#actor-transport-trial) for the former per-call process cost. The localization suite translates these paths to its
loop (`loop_points`); actors have no collision, so only the robot's
clearance matters.

### sim.launch.py: spawn_robot uses -string

`spawn_model` can report failure after a slow `sentry_v2` spawn succeeds;
check `model_names()`. Spawning inside the colliding chassis stalls `/clock`.
For the other robot, `opponent_driver` uses `OpponentMover` instead of
VelocityControl.

`-topic robot_description` makes `create` subscribe over ROS, and it reliably
misses `robot_state_publisher`'s TRANSIENT_LOCAL message. `ros2 topic echo`
got it instantly on the same QoS while a matched `spawn_sentry` waited 30+
seconds. That's a `ros_gz_sim create` bug, not a race, so delays don't help.
`-string` passes the URDF text directly.

### EKF ground-truth suite

This suite (`localization_suite.cpp`, run by `localization_tests.launch.py
suite:=ekf`) asks whether fusing `/scan_odom` into `/odom` through `ekf_node` gets closer to
where the robot really is, which the drift suite can't answer. Drift scenarios
run with noise off, so only slip corrupts `/odom`; at zero slip
`pose_emulator` reports exact ground truth and no EKF can beat it. Old "EKF is
worse than raw /odom" numbers came from that setup and say nothing about the
EKF. Those scenarios also score `map->nav_odom`, while the EKF's edge is
`nav_odom->root`, dominated by the robot's own motion.

It turns on drift and continuous slip, drives the same loop, scores both
estimators against `/sim/raw_odom` (mean, RMS, max Euclidean error), and
asserts the EKF's mean error beats raw `/odom`'s. The `none` fixture seeds the
EKF at its actual drive-loop spawn and adds that known boot translation to raw
POSE before scoring; both estimates are compared in field coordinates.

### Target driver / CV target emulator

The target doesn't exist in gz. `target_driver` integrates `(x, y, z)` on a timer
and publishes `nav_msgs/Odometry` on `/target/ground_truth_odom`, the same
stand-in approach as `pose_emulator`. That skips SDF, spawning and bridges, but
the target is invisible in the gz GUI; check it with topic echoes.

Both stamp from `self.get_clock().now()` (sim `/clock`). `cv_target_emulator`
stamps `panel_detections` headers at sample time plus `camera_latency_s` (0),
and holds messages in a queue for `publish_latency_s` (at least the camera
latency), so downstream `now - header.stamp` shows the delay. A late stamp is
the camera latency `target_tracker`'s own `camera_latency_s` has to undo.

With `origin_yaw` 0 (the node default) the path runs laterally at `x=3.0m`,
`y in [-2.4, 2.4]`, `z=0.3m`. `sim.launch.py` turns it about the field origin
by the spawn yaw, so from the default blue start it is field `y=3m`, 25-52 deg
left of the gun.
`path_angle_deg` turns it about `(center_x, center_y)`: 90 runs along x, down
the camera ray, and the bench's `path_params()` sets a centre and half-width
per path that keeps the near panel past ~1.2 m. Path params are read every
tick. The twist is expressed in the `target` child frame, as ROS Odometry
requires; consumers rotate it by the pose quaternion for world-frame
velocity. `bench_world` publishes the same convention.
Visible half-width at 3m is `3.0*tan(1.5184/2)` ~ 2.85m, so the outer panels
(0.3m out) keep ~0.15m margin with `origin_yaw` 0, the robot at the origin and
the head straight ahead. `max_accel`
(6 m/s^2) brakes the target to a stop at each end and ramps any change of
`target_speed`, and `max_spin_accel` (20 rad/s^2) does the same for `spin_hz`;
both are estimates. It used to reverse and change speed instantly.

`cv_target_emulator` computes camera pose by chaining `sentry_v2`'s fixed joint
offsets (root -> fastened_2 -> body -> headlink(yaw) -> head ->
headpitch(pitch) -> head_pitch -> cameralink -> camera), since sim runs no
`robot_state_publisher`. It reads joint angles from `/sim/raw_joint_states` by
name. None of `sentry_v2`'s joint origins rotate, so the head frame has the
gun on +x at zero yaw. The camera sits ahead of and above the pitch axis, to the
**left** of the muzzle (+y is left). The offsets are the `cameralink` origin in
[`sentry_v2.urdf`](urdf/sentry_v2/sentry_v2.urdf) and the `muzzlelink` origin in
[`sentry_v2.urdf.xacro`](urdf/sentry_v2.urdf.xacro).

See the [camera transform sign trial](docs/simulation-history-2026-11-02.md#camera-transform-sign-trial) for the old model debugging evidence.

`headlink` has been a continuous joint since 2026-07-28, matching the
free-spinning real gimbal. It used to be `revolute` with a +-pi limit;
`cv_head_aim` pegging at exactly +-3.14159 turned out to be its own software
clamp. `headpitch` keeps a +-0.6 rad limit, carried over from the old model
as a placeholder.

Target positions use REP-103 (x forward, y left, z up), not the optical frame
a real driver reports. Mislabelling optical as REP-103 would rotate every
detection by a fixed offset, the same bug class as rf2o's `angle_min` (179.81
degrees off, magnitude right). See the [target-bearing check](docs/simulation-history-2026-11-02.md#target-bearing-check) for the dated sign verification.

Detections outside the FOV (`horizontal_fov=1.5184`, vertical from 640x480) or
range (0.1-10.0m) aren't published, which exercises `point_to_cv_target`'s
watchdog. Inside, `noise_pos_stddev` (0.005m), `dropout_probability` (0.03, not measured) and
`publish_latency_s` (0.06s, a placeholder) all default on.

On top of the isotropic noise sits a D435-shaped ray model, since the tracker
has to be tuned on the noise it will meet: depth std `noise_depth_range_coeff *
range^2` (0.0036, 3 cm at 3 m, from the stereo baseline and a 0.08 px subpixel)
and bearing std `noise_lateral_rad * range` (0.003, about a pixel). Both are
datasheet estimates; measure them on the robot. Set both to 0 for the old
5 mm-only noise.

`emit_normal` (off) adds each plate's outward normal in the camera body
frame with `has_normal`, as keypoint PnP would: rotated about world up by
Gaussian noise whose std, also reported as `normal_yaw_std`, is
`roi_depth_node`'s [pixel-noise model](../Realsense_ROI_Depth_Rectifier/README.md#keypoint-plate-pose)
(`include/sim/normal_noise_model.hpp`) for `normal_keypoint_px_std` (1 px) on
the placeholder plate at the D435's 615 px focal length, floored at
`normal_yaw_std_floor_rad` (0.03). Yaw is weak head-on, where the std reaches
pi, and about 0.05 rad at 45 degrees and 3 m. A noisy normal facing away from
the camera is withheld, as the node drops that solve. With
`normal_flip_probability` (0) the normal is replaced by IPPE's mirrored
solution, reflected about the line of sight. `bench_world` does the same with
`normal_model:=analytic`, and runs the node's own solver with `normal_model:=node`
([tracking bench](#run-the-tests)). It draws normals after its position noise, so
those draws are unchanged.

### target_state_truth: the aiming bench's perfect knowledge

Stands in for the tracker on the aiming bench (`shot_hit.launch.py`), upstream
of the same target manager used by the robot. Estimation fixtures score every
raw `/cv/tracker/target_state` while the stand-in consumes `/cv/target_state`;
their input acknowledgment comes from the manager, including suppressed sends.
`bench_world` gates on the driving capture stamp on `/cv/manager/input_ack`,
including empty frames, rather than counting unrelated model and measurement
messages. Tracker TF drops use that topic for their no-model acknowledgment.
For each `/target/ground_truth_odom` sample it
publishes the target's `TargetState` at once, stamped with that sample's time:
the contract `TargetState.msg` sets for the tracker, a state describing the target
at its stamp. The [truth publication trial](docs/simulation-history-2026-11-02.md#truth-publication-trial) records the former timer lag.

Panel 0 (front) is always the tracked panel: `yaw` is the chassis yaw,
unwrapped, and `radius` is `[panel_radius_x, panel_radius_y]`. `z_offset`
carries the stagger, `[+stagger/2, -stagger/2]` (front/back above, left/right
below). `acceleration` is the velocity change over the last sample step: exact
on `target_driver`'s constant-acceleration stretches, one step late at each
switch. `valid` is always true, `confidence` 1, `robot_track_id` 1, `variance`
zero. `panel_stagger_m` follows the case's layout.

### MCB aim stand-in

The no-MCB benches compile the checked-out firmware's `AimPlanner.cpp` into
`mcb_aim`; no planner copy lives in sim. `Standin` uses the same `AimControl`
assignment lifecycle and measured-shot gate as `AutoAimAndFireCommand`.
See the [firmware design](../firmware/MCBV3/README.md#target-handoff-redesign)
for state transitions, ballistics and the full-panel gate; the
[wire contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#proposed-target-assignment-update-and-clear)
owns flag semantics and receipt expiry. The firmware checkout and matching
bridge messages are required to build the stand-in.

- Inputs: managed `/cv/target_state`, including independent `clear`, with wire
  age/confidence quantization; current raw-odom `/dji_serial_bridge/pose` at
  `shooter_z`; and idle `/cv/target` (200 ms validity).
- Cadence: 1 ms control ticks, 5 ms replans and linear rate advancement between
  solves. The ROS adapter processes intervening millisecond ticks before applying
  newly received input, preserving decision stamps when accelerated `/clock`
  updates coalesce timer callbacks. Gaps above its bounded catch-up limit discard
  missed decisions. The ideal gimbal follows requested angles/rates. Unit fixtures can
  supply physical measured motion to test misses. The ideal indexer uses the
  sentry firmware's heat estimate and 100 ms cooldown for fire requests.
- Outputs: `/mcb_aim_standin/aim` (`PointStamped`, raw odom, stamped at the current
  control decision) and `/mcb_aim_standin/fire` (`Vector3Stamped`, request stamp,
  `x` = request-to-muzzle latency, `y` = current decision-to-muzzle latency).
  `tick_topic` and `state_ack_topic` retain the bench's lockstep seams.
- Tuning is the sentry's own (`sentry_tuning()` in `mcb_aim.hpp`): `AimTuning`'s
  defaults plus the [chase jump hold](../firmware/MCBV3/README.md#chase-jump-hold),
  which those defaults leave off. A unit test compares it with the firmware's
  `makeTuning()`. Overrides: `spin_mode` (`firmware`,
  `chase`, diagnostic `shotgating`), chase settle/margin and panel switch margin.
  Firmware mode shares the high-spin cutout in the linked firmware design.
  Explicit `chase` disables that cutout for controlled comparisons.
  `fire_enabled:=false` keeps aiming without requests. `shooter_vel_lead:=false`
  zeroes the shooter velocity fed to the planner. `gimbal_lag_s` is removed;
  launch owners should remove that obsolete override.

The existing shot-hit scorer follows straight rays through the published aim
points with a perfect gimbal, rather than integrating the calibrated ballistic
model. It compares aiming continuity and hit placement; firmware hosted tests
validate drag/gravity and the measured-angle panel intersection. Neither this
fixture nor hosted wall timing establishes Type C scheduler timing. Three-run
nightly comparisons and validation are recorded in
[managed aiming, 2026-11-12](docs/managed-aim-2026-11-12.md).
The [spin-cutout measurement](docs/managed-aim-cutout-2026-11-13.md) compares
the parked pipeline with nightly and the managed chase planner.

### point_shooter

Our chassis on the aiming bench. A second `target_driver`, named
`shooter_driver`, with its output remapped to `/shooter/ground_truth_odom`,
bounces along `path_angle_deg` (default 0°, along y) at `shooter_speed` with
the same braking; `point_shooter` republishes each sample at once as `odom->root`
TF and `/dji_serial_bridge/pose` (`RobotPose`, rotating `twist.twist.linear`
from `root` into `odom` via `velocity_in_parent`), stamped with its sample
time. No noise or latency, so our motion is as perfectly known as the
target's. Because the point shooter's gimbal sits on the spin axis and is
perfect, chassis spin tests the `root -> odom` velocity transform rather than
offset-muzzle lever-arm motion. The
estimation bench's `chassis_spin:=` is where full-body spin is tested. The harness flies each shot from `root`'s interpolated position at
exit with `root`'s velocity added, as a real projectile would carry it.

### Sim clock

`/clock` for stacks with no gz: `rate` sim seconds per wall second, stepped
by measured wall time at 1 kHz.

### CV head aim

Subscribes the [stand-in](#mcb-aim-stand-in)'s aim `/mcb_aim_standin/aim` (so run
`auto.launch.py` alongside `sim.launch.py spawn_target:=true`; `/cv/target` is only
the idle look point now, which the stand-in falls back to) and
`/sim/raw_joint_states`, and publishes `/head_pan_cmd`/`/head_pitch_cmd`: the
sim's gimbal when the full stack runs in gz. No test scores its shots; the
aiming bench has its own perfect gimbal. The aim is an `odom`
`PointStamped`; each tick it goes into root at the newest `odom->root`, the way
the MCB holds it, then through the solve below.

`cv_head_aim_core::solve_head_angles()` attempts to invert the FK chain from root to the
`muzzle` frame (root -> body -> headlink(yaw) -> headpitch(pitch) ->
muzzlelink). `test/cpp/test_cv_head_aim.cpp` checks it against a separately
written FK, and `test_cv_bench.cpp` pins the C++ core header's constants to
`thornbots_pkg`'s URDF and checks sim's model against it.

The `muzzle` aiming origin stays on the pitch axis between the flywheels;
see [robot geometry](../thornbots_pkg/README.md#robot-geometry). Only its
lateral offset is taken from the CAD bore centre. Its position is invariant
under pitch, as required by the existing closed-form solver.

It aims along the ray from the muzzle; see the [muzzle-origin trial](docs/simulation-history-2026-11-02.md#muzzle-origin-trial) for the former root-origin error.

The existing solve is closed-form even though the muzzle's position depends on the yaw
being solved. It assumes the shot leaves along the head's +x, and whatever the yaw that
line passes `kMuzzleY` to the left of the yaw axis. So azimuth is
`bearing - asin(kMuzzleY / horizontal_range)`, with bearing and range taken
from the yaw axis, and pitch follows from the elevation seen from the unpitched
muzzle at that azimuth. The pitch-axis origin makes that elevation independent of pitch.
Head yaw is the azimuth, because `headlink` turns about +z, CCW like the MCB's
`head_yaw`.

Current firmware coordination is maintained in the [bridge README](../ros2_dji_serial_bridge/README.md#where-the-firmware-stands); the [earlier suspicion](docs/simulation-history-2026-11-02.md#firmware-solve-suspicion) was not verification.

Every `control_rate_hz` (30) tick it commands `current + gain *
wrapped_error`. A timer, not aim arrival, drives it;
per-message updates let the setpoint race ahead of the joint in early tuning.
`gain` is 1.0, the IK angle itself, leaving tracking to gz's joint PID. The [head controller tuning](docs/simulation-history-2026-11-02.md#head-controller-tuning) records the earlier lag and removed sign parameters.

With no new aim it keeps commanding the last aim point (fixed in `odom`),
without re-homing, since a lost target is usually a brief FOV gap. Every aim message is
a point to follow, planned or idle.

### MCB emulator

T31 hit-angle and report-latching status, plus a separate parked E2E
comparison and the hosted/Renode injected-hit physics checks:
[T31 verification](docs/t31-hit-contract-2026-10-14.md). The #14 angle-common
drive/match comparison is in the
[Thornbots hit-permission report](https://github.com/Thornbots/thornbots_pkg/blob/54c0bd99e6e48c4cfdb522509bf490706aa4b84e/docs/hit-permission-2026-10-15.md).

Motor-path validation: [2026-10-11 report](docs/mcb-motor-plant-2026-10-11.md).
Raw aim/localization isolation and combat limits:
[controlled comparison and three-repeat results](docs/aim-localization-coupling-2026-10-11.md),
[follow-up frame/timing and repeatability investigation](docs/aim-followup-2026-10-12.md),
and the [2026-10-12 accuracy investigation](docs/aim-accuracy-2026-10-12.md).
The accuracy investigation records hosted-fixture measurements from a source
snapshot before track I; it does not establish board accuracy. Board boot,
UART/CAN and gz validation are in the [Type C report](docs/mcb-type-c-2026-10-11.md)
and [board auto-drive report](docs/mcb-auto-drive-2026-10-12.md).

#### Chassis power limit

Referee frame `0x0201` carries the sentry's chassis power limit from the
`chassis_power_limit` parameter of `/mcb_emulator`, in watts (0..65535). It
defaults to the
[3v3 limit](../docs/ARCC_2026_SENTRY_CONTEXT.md#sentry-limits-autonomy-and-combat-3v3), 80.
For the [Sentry Tournament](../docs/ARCC_2026_SENTRY_CONTEXT.md#sentry-tournament-new)
run `ros2 param set /mcb_emulator chassis_power_limit 120`. The sim reports no
power draw and a full buffer, so it does not model the overlimit cut.

#### Launcher heat

The hosted and Renode backends receive the sentry heat limit and cooling rate
in referee frame `0x0201` and the actual barrel heat in `0x0202`. The referee
charges heat at physical projectile exit and cuts launcher power when
the [competition thresholds](../docs/ARCC_2026_SENTRY_CONTEXT.md#sentry-limits-autonomy-and-combat-3v3)
are exceeded. Exits that trigger or occur during a lock publish on
`/mcb_emulator/locked_shot` and fail the E2E suite. The aim bench applies
the same rules to its exits and checks that requests are at least 100 ms apart.

The cold referee budget holds 26 rounds before cooling, with 3 rounds/s
of sustained cooling. Cooling continues during a burst. The firmware
and stand-in estimate heat at request time and keep one extra round of
headroom for feed timing. The bench denominator uses the full referee budget.

#### Lockstep startup

`e2e.launch.py` defaults to `lockstep:=true`. The gz `LockstepGate` holds
in `PostUpdate` at each 5 ms MCB acknowledgment deadline. The gz MCB system publishes
`/mcb_emulator/tick` after each 1 ms firmware tick and application of its motor
outputs. `lockstep_coordinator` waits for that stamped
`std_msgs/Header` before releasing the next deadline. Its schedule is anchored
at sim zero; delayed acknowledgment
arrival never sets the phase. Without strict startup, physics runs free until
the first acknowledgment.

The coordinator's opt-in `strict_startup:=true` must be paired with the gate's
SDF `<strict_startup>true</strict_startup>`. The gate starts held and the
coordinator releases the earliest positive scheduled deadline, rounded up to
the physics step. A phase-zero 5 ms chain first holds at 5 ms, allowing firmware
to run before its first acknowledgment; no acknowledgment at zero is required.
The coordinator repeats bounded releases during discovery and waits for each
due acknowledgment without learning or skipping phase. A missing hold or ack
reports an error and stops the coordinator; the strict gate stops Gazebo on its
own timeout instead of running free. Set the gate timeout longer than the
coordinator timeout to preserve its diagnostic.

For an exact epoch-zero barrier, start Gazebo paused (omit `-r`) with the
strict gate's SDF `<epoch_zero_startup>true</epoch_zero_startup>`. The gate
reports a hold at zero while returning from paused updates, so scene and
create services can initialize models. It unpauses Gazebo only after a positive
release; starting this mode in a running or nonzero world fails closed.
The ordinary strict gate first holds after a physics step and cannot prove
epoch-zero initialization by itself.

Strict startup can also require `readiness_topics`, a list of distinct ROS
topics carrying reliable, transient-local `std_msgs/Header` messages. Each
publisher confirms initialization at simulation epoch zero with stamp zero.
The coordinator waits for every topic and an actual gate hold at zero before
the first positive release. Readiness may arrive before discovery; duplicate
zero messages are harmless. A nonzero readiness stamp, advance before the
barrier, gate failure or missing readiness stops the coordinator without a
positive release. `startup_timeout_s` bounds this wait independently of
`max_wait_s`, the deadlock guard on each subsequent tick. Set the strict gate's
timeout longer than both waits to preserve coordinator diagnostics. Status
includes the missing topics and startup failure reason. Lockstep E2E
launches use them by default ([startup](#coordinated-uart-fixtures)).
The [startup investigation](docs/lockstep-startup-2026-11-04.md) records the
real Gazebo validation and remaining integration limits.

Lockstep E2E stages also set `point_to_cv_target`'s `allow_latest_tf:=false`
([the robot default stays true](../thornbots_pkg/README.md#point_to_cv_target)):
its TF reads are stamped 0.05 s (0.1 s for `nav_odom->odom`) before the tick and every miss is counted on
`/point_to_cv_target/latest_tf_fallbacks`. The harness prints the count with the
lockstep summary and fails the run unless it is 0.

The scored harness is a chain too. `e2e_suite` ticks every 50 ms, 1 ms after the other
chains' boundaries (`harness_chain:=true`, acked on `/sim/e2e/harness_ack`), and acks tick T
only once it has made every decision for it, so physics is held at T meanwhile. Bring-up
ends at a fixed 10 s of sim time, every cell starts on a whole simulated second, and
a scoring window keeps only shots and states stamped inside it. The MCB plugin serves its
parameters from a thread of its own and applies a change on the first step after it, so
the harness's referee and drive changes land on a known step even while physics is held.
`check_lockstep` prints each chain's holds and wall wait, the longest-holding chain and
RTF with its summary.

##### Lockstep waits and load

A held tick lasts as long as its producer's wall-clock work: `e2e_suite` writes a
cell's results, checks the graph and sets the next cell's target while physics is held
at the cell boundary. That work scales with host load; at RTF 0.62 it passed the
coordinator's former 2 s per-wait limit and failed a correct run. So no lockstep wait
measures speed. The coordinator waits on a live producer, repeating its release every
100 ms so the gate's `max_wait_s` counts only coordinator silence. It fails the tick
at once, naming the topic, when a missing ack group (or the UART flush) has lost
a publisher it had, and after `max_wait_s` (default 60 s wall) of a live but silent producer:
deadlock detection, set above the harness's own bounded waits. Status reports each
chain's `longest_s` hold. The harness throws as soon as the launched stack exits, and
calls a clock with no tick for 90 wall seconds stalled, after the coordinator's guard.

`OpponentMover` (path samples) and `match_environment` (Gazebo truth and sentry odometry in
`mcb_match`) wait for their inputs under the same 60 s guard. If it expires they log
`lockstep timeout:` and publish `/sim/lockstep/timeout`, which fails the strict session; they
never continue on older or partial data.

Random draws are keyed, not streamed ([`keyed_noise.hpp`](include/sim/keyed_noise.hpp)):
`detector_standin`'s ray noise (when enabled) is drawn per (seed, opponent, capture
stamp, panel) and `match_environment`'s ghost aim noise per (seed, ghost, truth
stamp), so a draw never depends on how many other draws or which robot's message
came first, as in `bench_world`. Ghost fire timing is deterministic (0.5 s apart).

Every Jetson-side producer of a UART frame is a chain too (`producer_chains:=auto`, on
with epoch-zero startup; `PRODUCER_CHAINS` in [`e2e.launch.py`](launch/e2e.launch.py)).
Each holds physics at its node's own tick and waits for an ack group `a|b`: the bridge's
`~/tx_ack/<type>` (the frame reached its queue) or the producer's none-mark (nothing to
send this tick). Chains: `cv_target` (40 Hz), `detector` (60 Hz, through selector and
tracker; the tracker is told to run `process_delay_s` 25 ms after the capture so it, and
its stamp, sit on a hold), `manager` (`target_manager`'s 5 ms decision grid, acked per
tick on `/target_manager/tick_ack`, so a confidence-decay clear decided between frames
reaches the firmware at its tick), `nav` (10 Hz), `ekf` (counted acks: one relay frame or mark
per tick, including a none-mark for invalid map results when stamped TF or
fresh backend covariance is unavailable; the stock EKF's period is set to 34 ms, a whole number of ms, and it takes its
phase from the first non-zero clock, which `boot_hold_s` fixes; `pose_consumed` ends that
hold only when the EKF answers a request, so its tick timer exists) and `scan` (rf2o's quality
diagnostic per lidar scan, [following the scan stamps](#lidar-scan-schedule)). MCB POSE frames are not a
chain: the plugin holds at a delivered POSE until `pose_consumed` reports `/odom`, the EKF
input, the relay and TF `odom<-camera/muzzle` at its stamp. The bridge queues frames
(`sim_tx_queue`) and the coordinator flushes the queue after each hold's chains answer, so
frames from producers that fire at the same instant reach the PTY in a fixed order (type,
stamp) and are gated on the hold time, not on a clock that may trail. The map-pose publisher produces a valid or invalid result per EKF input; it
never waits for a future scan while physics is held. The relay decides on
that result's input stamp (`message_clock`). `mmm`, whose ping protocol runs on wall
time, is not launched.

rf2o's result reaches the stock EKF through `scan_odom_gate` (a sim node): it holds each
`/scan_odom` back and releases it, once the navigation adapter's output carries it, at the
`ekf_pre` chain's hold, one step before the first EKF tick at least 30 ms after the scan.
Without it a result reached either of two ticks, depending on wall timing. rf2o also runs
with `extrinsic_lookahead_s:=0.001` (launch argument `rf2o_extrinsic_lookahead_s`), so a scan
stamped on a head-TF sample is looked up the same way whether or not the next sample has
arrived ([rf2o](../rf2o_laser_odometry/README.md#extrinsic-lookahead)).

The EKF is the Thornbots [`robot_localization` fork](../robot_localization/README.md#thornbots-fork)
with `deterministic_measurement_order` (equal stamps pop by topic) and `publish_queued_stamps` (a
Header per measurement it has queued), both set by `ekf_deterministic_order:=true`
(`producer_chains` sets it and refuses to launch on the stock package). `pose_consumed` and
`scan_odom_gate` wait for that ack, so a tick cannot miss a measurement that was published
before it. A group topic suffixed `@hold` or `@tick` is satisfied only by a message stamped
exactly the chain's hold or tick (the `detector` chain: a TARGET_STATE ack at its hold, or a
none-mark at its tick), so a later frame's mark or an earlier frame's ack cannot release a tick.

The other inputs that used to depend on message timing are keyed by stamp too:

- `target_driver` and `match_environment` step and stamp at their own scheduled ticks (not the
  clock a callback happens to see) and send a sample again while the clock stands still.
  A change made by the harness (`effective_s`, `start_time_s`) applies to ticks after the
  harness tick it was made at.
- `OpponentMover` (with `path_hz`) waits for the path sample of the latest tick before each step and
  uses that sample, never a newer one that has already arrived. Before the producer's first tick
  (its first sample is stamped with that tick, 17 ms at 60 Hz, and is resent during a long board
  boot) there is no sample and the model holds still; it waits only for ticks from the first one on.
  In `mcb_match`, the head angles ride
  in the path's twist and the mover sets the joints itself (the head PID controllers are removed
  from those models), `match_environment` takes the gz truth and the sentry's odometry as of fixed
  offsets before each tick once they have arrived, and `waypoint_nav` reports ready only after its
  referee subscription has matched (a best-effort sample sent earlier is lost).
- `target_tracker` queues empty frames behind earlier ones and (`tf_lookahead_s`, 1 ms here)
  waits for TF newer than its query, as rf2o does.
- The scorer counts its windows in chain ticks (`run_to`, `tick_s()`), not in the clock it has
  seen, and waits for the coordinator's status without stepping. AMCL's map-frame errors
  (`localization_*`, `navigation_*`, `map_navigation_*`) are only in `poses.jsonl`: AMCL is
  not run-to-run identical. Its absolute corrections now affect firmware
  navigation; parked aim continues in raw odometry. A per-EKF map result
  (including invalid results) keeps lockstep live without making AMCL particles
  deterministic. AMCL answers every scan, the `scan` chain waits until
  `map_pose_publisher` has seen it, and that publisher answers an EKF tick only once
  AMCL has answered every scan `AMCL_DELAY_S` (50 ms) or more before it, using only
  those. AMCL starts from the spawn prior at the first scan from 5 s with
  `amcl_seed` (default 1), whatever its wall-timed activation and `/initialpose`
  did ([lockstep AMCL](../sentry_localization/README.md#configamclyaml)). Before this,
  AMCL's compute time and start chose RELOCALIZE, so the route and the drive-phase
  engagement followed host load
  ([measurements](../docs/investigations/drive-wallclock-2026-11-27.html)).

Run-to-run differences are located with `MCB_UART_TRACE=<file>`, which makes the MCB
plugin log `<sim ns> <bytes> <hex>` for every Jetson-to-MCB read; diff two runs' traces to see
the first frame that reached the firmware on a different step. The measurements and the
remaining work are in the
[T17 investigation](docs/t17-consistent-runs-2026-11-05.md).

In epoch-zero runs the MCB publishes clock zero until physics is released.
The first 1 ms hold continues until the pose probe sees the EKF output and
the pose-consumption endpoints. This lets the EKF start its timer at that
same first positive clock even if the process is late. Waypoint navigation
and the scorer subscribe reliably to the held clock. The scoring window
counts advancing simulation time and has a wall-clock guard for stalled
ticks.

`/sim/lockstep/status` reports holds, per-chain wall wait and timeout counts.
The harness requires fresh status, at least one hold, and zero timeouts;
the native log checker also rejects gate/coordinator timeout messages.
`lockstep:=false` retains the ungated control run.

##### Lidar scan schedule

The period of the lidar is `update_rate` in the URDF (11.2 Hz, 89.29 ms); `e2e.launch.py`
reads it from there. gz stamps on whole milliseconds, and how it rounds depends on
`gz-sensors-vendor`: 0.0.6 repeats 89 ms steps (179, 268, 357 ms), 0.0.8 rounds each multiple
of the true period up (179, 268, 358 ms). So the `scan` chain (`follow_acks`) and
`scan_odom_gate` share [`ScanSchedule`](include/sim/scan_schedule.hpp): the next scan is due
one period, rounded down or up to a step, after the stamp of the last one. Physics holds from
the earlier of the two, so nothing depends on wall time. A lost scan leaves the hold
unanswered until the `max_wait_s` guard, and an answer stamped outside that window, early or
late, fails the run at once.

That grid needs a scan at time zero. gz sets the lidar's phase in the frame that creates it:
with a subscriber it scans at 0 and then at 89, 179 and 268 ms; without one it scans first at
90 ms and then at 178 ms, a step early. The ROS bridge connects at about the same moment, so
which one a run got depended on the host. The gate therefore subscribes to the lidar itself
(`<epoch_zero_scan_topic>`) before any model exists, and keeps the world at zero until that
scan arrives.

#### Coordinated UART fixtures

With `run_tests:=false uart_relay_fixture:=true`, e2e routes the firmware UART
through a plugin-owned socketpair and independent 8N1 queues to the bridge PTY.
`uart_baud` configures both directions and the bridge (default 115200);
`mcb_read_delay_ms` adds receive delay (default 0). Bytes
are delivered at the first 1 ms physics tick after their wire deadline; queued
relay writes survive backpressure. This experimental fixture has no frame capture
metadata or bridge publication acknowledgment. Bridge stamps therefore include
grid and scheduling error, and this fixture does not establish deterministic UART
lockstep. The suite does not accept these overrides until it forwards them.

`uart_deterministic` (default `auto`, which follows `lockstep`, so every scored
stage on either backend) enables the bridge metadata and per-frame acknowledgment
hold; `true` without lockstep is rejected. The suite forwards no UART override.
In this mode the bridge's Jetson-to-MCB busy gate runs on the same sim-clock wire
([bridge](../ros2_dji_serial_bridge/README.md#simulation-capture-metadata)). Frame
capture uses the firmware cycle in which the first byte was observed; an
unattributed byte, malformed frame or bad acknowledgment fails the session.
The MCB plugin emits one `/sim/uart_clock` Gazebo message per 1 ms step before
firmware work. In this mode the clock bridge routes that topic to ROS `/clock`;
Gazebo's native `/clock` remains separate for the lockstep coordinator. The
plugin waits for the exact ROS clock and frame acknowledgments in `PostUpdate`
without republishing time. Clock discovery or acknowledgment loss fails within
the wall-time limits instead of advancing physics.
For a paused epoch-zero startup, `sim.launch.py` additionally accepts
`uart_epoch_zero:=true`. It starts Gazebo paused and retransmits only clock zero
at 50 ms wall intervals until the plugin and bridge have actually received it
and the transient-local zero Header on `uart_epoch_zero_ack` (default
`/detector_standin/ready`) arrives. The plugin then publishes the latched
`/mcb_emulator/epoch_zero_ready` Header. A strict coordinator must wait for
that topic before releasing physics; use `lockstep:=true` to load the
epoch-zero gate. Starting unpaused, a nonzero clock or
acknowledgment, or a missing acknowledgment within 30 seconds fails closed.
Positive clock publication remains one message per physics step. This option
requires `uart_deterministic:=true`.

Every lockstep E2E stage starts this way by default
(`deterministic_epoch_zero:=auto` follows coordinated UART; `false` keeps the
wall-timed launch, with `ROBOT_DELAY_S` and a spawn timer, for the ungated
control). Run it directly with, for any stage and either backend:

```sh
ros2 launch sim e2e.launch.py run_tests:=false backend:=hosted stage:=mcb_match
```

The paused gate waits for the robot and opponent scene checks, detector and aim
timer initialization, MCB bootstrap and `startup_barrier` before the first 5 ms
release. The barrier (`startup_barrier`) publishes zero-stamped readiness once
every node of the stage's stack is in the ROS graph and the discovery sockets of
this ROS domain have gone 4.5 s of wall time without dropping a packet. A whole
stack starting at once overflows those sockets, and Fast DDS repairs a loss only
at its next announcement (3 s) and endpoint heartbeat (1 s). A first message
published before that has no reader, so it is lost and the run stalls. The wait
covers one such repair; it doesn't check each publisher and reader. The gate
holds simulation at zero meanwhile, so no startup step is timed against the
simulation clock. Parked also waits for
`target_driver`'s epoch-zero timer; driving and match wait for
`match_environment`'s. Driving and match spawn every ghost (match: both
opponents and the ally) at the position and yaw `match_scenario` samples at
t=0, verified in the paused scene. The EKF starts at epoch zero from the
spawn team's start (`seed_known_team:=blue`, which skips only its wait for
referee and `/odom` data); the map backend keeps its referee gate, and
`initial_pose_setter` gives AMCL its start pose by wall-timed retries once TF
exists; with producer chains AMCL restarts from the same prior at 5 s, so those
retries cannot reach the hit path. `epoch_startup_timeout_s` defaults to
90 s hosted and 1200 s for the board, which boots inside robot creation; the gate
and spawn check wait 60 s longer. Optional `epoch_coordinator_delay_s` and
`epoch_readiness_extra` exercise startup order and missing-readiness failure.
The [startup evidence](docs/e2e-epoch-zero-2026-11-04.md) records the
observed first stamps and the remaining downstream gates.
With the hosted firmware built, exercise the plugin, PTY, bridge and ack faults
in an isolated container from the workspace root:

```sh
python3 src/sim/test/test_uart_plugin_integration.py \
  /workspaces/isaac_ros-dev/src/firmware/MCBV3/MCB-project/build/sim/scons-release/MCB-project.elf
python3 src/sim/test/test_uart_epoch_zero.py \
  /workspaces/isaac_ros-dev/src/firmware/MCBV3/MCB-project/build/sim/scons-release/MCB-project.elf
```

Lockstep gates the MCB batch and, with the default coordinated UART, every
MCB-to-Jetson frame in sim time (bytes x 10 / `uart_baud`); the producer chains and
epoch-zero startup below make repeated hosted runs of every `mcb_parked` cell,
`mcb_drive` and `mcb_match` write identical `shots.jsonl` and `states.jsonl`
([measurements](docs/t17-consistent-runs-2026-11-05.md#2026-11-06-pass-3-the-remaining-timing-races)).

The on-demand transport test runs a small gz world in its own process group
and checks held clock, legacy phase and timeouts, plus strict startup discovery,
delayed and missing acknowledgments, progression and gate timeout:

```sh
ros2 run sim lockstep_suite
```

The explicitly selected hosted backend compiles and runs the checked-out `firmware/MCBV3` C++ sources.
The Python control port has been removed. `include/sim/mcb_firmware.hpp` transports hardware
readings and DJI CAN feedback to `MCB-project/src/hosted/main.cpp`, which instantiates the actual
`SentryControl` and runs its command scheduler in 1 ms steps. UART1 uses the
PTY attached to the real `dji_serial_bridge`; MCBV3's own DJISerial parser,
mailbox, JetsonSubsystem, ballistics, aim/fire and drive commands run unchanged.

From the workspace root, in the ROS container:

```sh
git -C src submodule update --init --checkout firmware/MCBV3
git -C src/firmware/MCBV3 submodule update --init taproot-scripts
apt-get install -y scons g++-14 python3-jinja2
src/sim/tools/build_mcb_firmware.sh
colcon build --packages-select sim --symlink-install
ros2 launch sim mcb.launch.py backend:=hosted
```

Use `drive:=simple` (the remote's right switch up) or, with
`backend:=hosted`, `drive:=auto` (scheduled directly); both follow NAV_GOAL,
so the robot drives only while something publishes `nav_goal`. The default `stop` parks the
robot under centred manual drive. With main's firmware the keyboard peek
release schedules beyblade at boot, so the parked chassis spins. Foxglove is
off by default (run `ros2 launch sim foxglove.launch.py` beside it); gz/rviz open where a display is available. This launch uses the actual MCB
and bridge without an opponent; the `e2e.launch.py` stages score it.

`firmware_binary:=/path/to/MCB-project.elf` selects another hosted build;
`MCB_FIRMWARE_BINARY` supplies the default for both the gz system and tests.
The normal default is the firmware's `build/sim/scons-release/MCB-project.elf`.
Re-run the build after firmware edits: SCons tracks the original sources and
headers. There is no Python `firmware_fixes` overlay; the firmware under test
is exactly what the checked-out C++ implements. This is a host executable,
not the STM32 ELF flashed to the board.

#### Type C board execution with Renode

The default `backend:=renode` in the MCB and E2E launches uses Renode 1.17.0's Cortex-M4/STM32F4
platform and the normal `scons build robot=sentry profile=release` ELF.
`mcb_type_c` extracts that ELF's flash image and loads its symbols separately:
loading all ELF physical segments directly overlaps the initialized-data image.
The reset vector, startup constructors, RAM initialization, peripheral drivers,
interrupt handlers, 4,000-sample IMU calibration and command scheduler execute
from the board binary. The adapter does not write firmware RAM or force its state.

Renode was selected because QEMU's
[`STM32F405` SoC](https://github.com/qemu/qemu/blob/615ece3c406b262996e569f29ea6eed0d81c4d8d/hw/arm/stm32f405_soc.c)
still maps I²C, CAN, GPIO and DMA as unimplemented devices. That board would
need new controller models before this firmware could use its hardware paths.

Build in the Linux ROS container with ARM GCC 13, GCC 14, CMake and SCons:

```sh
src/sim/tools/install_renode.sh /tmp/mcb-renode-1.17.0
(cd src/firmware/MCBV3/MCB-project && scons build robot=sentry profile=release -j4)
colcon build --packages-select sim --symlink-install --cmake-args \
  -DSIM_RENODE_ROOT=/tmp/mcb-renode-1.17.0/renode_1.17.0-portable
ros2 launch sim mcb.launch.py backend:=renode drive:=stop
SIM_MCB_BACKEND=renode ros2 run sim mcb_physics_suite
ros2 run sim mcb_renode_connection_suite
ros2 run sim e2e_suite --backend renode --stage mcb_parked \
  --e2e-speeds 0 --e2e-paths lateral --e2e-duration 10
```

`SIM_RENODE_ROOT` enables the adapter at build time; `MCB_RENODE_ROOT` can
override the portable installation at runtime. Keep the install outside
`/tmp/renode-*`, which Renode owns for temporary-directory cleanup.
`firmware_binary` selects the board ELF with this backend. Startup waits up to 600 wall seconds for a valid
board POSE after calibration; gz physics starts after that stationary boot.
The board's boot clock therefore leads sim time by the calibration interval.
Per-run extracted flash, platform, script and Renode log remain in the printed
`/tmp/mcb-type-c-*` directory. The adapter owns and shuts down its Renode process.
Supported drive selections are `stop` and `simple`; `auto` and `external` are
hosted fixture controls and are rejected by the board adapter.
Both parked backends face the common start heading and use the same
firmware ingress and shooter-relative target paths. The calibrated gyro starts
at zero; the hosted fixture
can supply an arbitrary initial gyro angle directly, which the board cannot.
`backend:=hosted` explicitly selects the faster native fixture. All E2E stages
use the firmware's `AutoDriveCommand` with either backend; they arm it
after bring-up through the modeled remote, and the robot stack's
`waypoint_nav` supplies its NAV_GOALs, rather than sim publishing velocities.

The Jetson PTY transports actual USART1 bytes. While nothing reads it, bytes it
cannot hold are discarded and counted in the log, as on a real UART. Referee packets enter USART6,
and DBUS packets enter USART3 (remote absent through the power-on guard and
stationary calibration so firmware samples its yaw home, then centred sticks; right UP selects auto-drive, MID parks). `auto_fire:=false`
selects left MID and also disables firmware auto-aim, as with the hosted fixture.
`renode/TypeC.cs` models BMI088 SPI registers/chip selects, Pico I²C pod
readings and the MT6701 absolute encoder. The IMU is modeled in the yaw-link
frame, independently of barrel pitch. All three local angular-velocity and
specific-force components come from that link's gz pose, angular velocity and
linear acceleration, with Earth gravity included. Thus chassis tilt and
translation reach the real BMI088 SPI driver/AHRS. The exact sensor mounting
pose, noise and vibration are not robot measurements.
CAN feedback is staggered across each 1 ms virtual step to respect the board's
three-frame RX FIFO. Board-generated `0x200`/`0x1ff` commands feed the same
gz motor plant as the hosted backend. Each bus has its own `TypeCMotors` device;
feedback and DR16 repetition run on Renode's virtual clock. The adapter avoids
1.17.0's C CAN callback registration, which omits the bus descriptor and can
return CAN1 commands for both buses. It reads commands from the two devices
after advancing instruction execution. The control connection reconnects every
10,000 requests to bound 1.17.0's receive-thread stack growth; machine state
and peripheral timers continue across reconnects. It waits for the server to
listen again before calling the C client, whose failed-connect path can exit
instead of returning an error.

`TypeCCan` corrects Renode 1.17.0's CAN2 software-reset path: reset preserves
CAN1's shared filter banks instead of disabling wheel feedback. The on-demand
connection suite checks this register invariant as well as reconnects.
The motor device exposes generated-feedback counts separately from commands;
counts alone do not prove firmware reception.

The E2E harness sets no wall-time budget per scored sim second on either
backend. Its clock-stall guard and lockstep timeout rejection remain active; a slow emulator is not a passed test.
Board lockstep learns a hold one firmware batch ahead, rather than using the
hosted look-ahead. A long simulated look-ahead can exceed the coordinator's
wall deadline on a slow board emulator; reducing that startup distance keeps
the deadline and timeout rejection intact. The
[accuracy investigation](docs/aim-accuracy-2026-10-12.md#board-execution-controls)
records the controlled nightly/treatment settings.
`mcb_renode_connection_suite` exercises reconnects without booting firmware and
checks that peripheral state survives; it is built when `SIM_RENODE_ROOT` is set.

The I²C model derives from Renode infrastructure
[`066a7f13`](https://github.com/renode/renode-infrastructure/blob/066a7f13c052215632d469c995c89aea37c573b1/src/Emulator/Peripherals/Peripherals/I2C/STM32F1_I2C.cs)
under its retained MIT license. Its two local corrections clear STOP when the
condition is emitted and derive byte timing from CCR/DUTY instead of the APB
clock. SysTick uses an effective 21 MHz because this firmware selects AHB/8
and Renode ignores CLKSOURCE; DWT remains 168 MHz.
The firmware's divide-by-zero trap writes are enabled in the NVIC model.

This is instruction/peripheral execution, not a cycle-accurate STM32 timing
measurement. Renode's instruction timing cannot certify real 1 kHz deadlines.
UART input currently enters device queues without wire serialization; sensor
noise, thermal transients, bus faults and full device register behaviour are
not modeled. Projectile exits follow forward indexer shaft travel in the motor
plant, using the estimated gearbox/chamber geometry; reverse unjam travel is
not counted again. This observes physical indexing, rather than reading or
instrumenting firmware counters. A loaded-cartridge reverse stop supplies
the CAN stall current used by the firmware's indexer homing routine; its
geometry and load remain estimates, with no finite ammunition model.
Both backends score modeled physical exits; hosted firmware also exposes
issued-shot counters for debugging. The [indexer recovery investigation](docs/mcb-indexer-recovery-2026-10-12.md)
explains why those observations must be distinguished.

#### Shared motor plant and UART transport

The hosted fixture's fake interfaces are calibrated IMU readings, Pico
odometry, centred DBUS input with both switches up, referee UART frames,
ADC and CAN motor feedback. The DBUS and referee packets go through the
real parsers. Referee state remains live node parameters. Sim captures its own
Gazebo spawn to map truth displacement into pod readings. The hosted and Type C
pipes emit only `MCB3`, with no start coordinates before the first tick output.
Raw POSE therefore starts at zero at any spawn, independently of firmware routes.
Sim's Jetson launch fixtures explicitly pass `red_start_x`, `red_start_y`,
`blue_start_x`, `blue_start_y` matching their ARCC spawn configuration
(`sim/field.py`; red `(-5.25, -3.0)`, blue `(5.25, -3.0)`, also the Jetson defaults).

`McbFirmwareSystem` owns the firmware process and PTY inside gz. It reads
pose, twist and gimbal joints from the ECM, runs one firmware cycle per 1 ms
physics step, then applies motor outputs as joint torques and a chassis wrench.
`mcb_physics:=true` removes both JointPositionControllers and VelocityControl.
The UART bridge starts after `mcb_ready` observes a CRC-valid POSE on the PTY,
or with coordinated UART once the PTY exists.
The PTY link defaults to `/tmp/mcb_emulator_pty-<GZ_PARTITION>-<ROS_DOMAIN_ID>`
(`mcb_device_link:=` overrides), so concurrent stacks keep separate UARTs. The
plugin refuses a link whose pty a live stack still owns and removes only a link
that still names its own pty.
It waits 30 wall seconds for hosted execution or 600 for Renode boot.
The former ROS timer adapter
is removed; `mcb.launch.py` uses this same physics path.

The motor plant in `include/sim/mcb_motor.hpp` returns DJI 8-byte encoder,
signed shaft-RPM, current and temperature feedback for all ten motors. The
firmware's own CAN parser, encoder interface and controllers consume it. Yaw
and drivetrain commands are M3508 current units; pitch uses GM6020 voltage
and a back-EMF/resistance model. Gear ratios and motor constants follow the
sentry firmware. Pitch encoder packets include the inverted motor's gearbox
angle and firmware zero offset; a hosted UART regression round-trips positive,
negative and zero Gazebo joint angles through the real encoder parser to POSE.
The chassis uses an omni-wheel force/velocity projection with
estimated per-wheel traction, capped using the total model mass read from gz
inertials; wheel speeds assume rolling without slip.
Flywheel, indexer and odometry-motor rotors have estimated inertia and load;
they have no mesh in gz. This validates control against a motor plant, not
measured tire, ESC, gearbox or launcher behaviour.

The plant adds passive wheel/roller resistance to the frictionless CAD contacts:
`rolling_resistance=0.03` times each wheel's nominal normal load, smoothed
through zero tangential speed. It dissipates motion without clamping chassis
velocity or pose. Firmware parking is main's hold, confirmed on the robot: centred
manual drive commands zero wheel velocity and the stop command writes zero
current. Neither latches a position, so navigation corrections cannot move it.
This coefficient is estimated, not a measured tire parameter. `mcb_parked`
records maximum truth displacement in `parking.jsonl` and rejects cells
moving more than 0.03 m. Only the hosted direct-sensor fixture delays gyro
yaw/rate by eight 1 ms ticks to match the firmware predictor; the board path
runs the full IMU filter, which owns sample age. CAN feedback stays current.
The hosted E2E profile uses zero residual yaw lag after setpoint-rate
filtering and the robot-timed 20 ms indexing delay (the chamber-exit point
`ProjectileExit::kExitTravel` is placed to match the first feed from rest).
Spinning uses the firmware's default chase policy; E2E does not override it.
These are model calibrations; board gimbal timing remains uncalibrated.
Calibration and rejected treatments are recorded in the
[accuracy investigation](docs/aim-accuracy-2026-10-12.md), hosted
fixture measurements rather than board accuracy evidence.

`/mcb_emulator/shot` is the physical chamber-exit event inferred from CAN
indexer motion, stamped at that physics sample on both backends. The native
scorer launches at that stamp and adds no firing-delay estimate. Flag-only
diagnostics use the requested exit delay from CV_TARGET, without adding a
second indexer-latency estimate. Hosted
firmware request counters remain debug outputs, not physical shots.
The exit counter follows successive chamber planes without requiring a stop
between feeds. Its forward high-water mark prevents reverse unjamming from
counting an emptied chamber again. The estimated indexer plant can overshoot
the next exit plane while braking, so physical exits need not match firmware
request counts or retain the first feed's latency during continuous firing.

`/mcb_emulator/gimbal_setpoint` publishes hosted firmware desired field yaw and pitch
at 100 Hz for command-versus-achieved diagnostics; it carries the physics
stamp and does not change the UART payload.

`/mcb_emulator/motors` publishes `sensor_msgs/JointState` at 100 Hz, stamped
with the physics sample time. Names identify CAN bus and hexadecimal motor
ID; positions and velocities are shaft radians and rad/s, effort is shaft
torque in N m. This is plant feedback, not a new firmware UART message.

The focused integration check drives the native UART aim command directly,
with gz gimbal inertia and no CV/localization stack:

```sh
ros2 run sim mcb_physics_suite
```

#### Chicken mode check

`mcb_chicken_suite` (a `colcon test` gtest that skips without the hosted
firmware) uses that world with the fixed base replaced by a `tilt` joint. It
pitches the chassis ±4° for 0.4 s at a time, about a `mcb_match` braking
pitch, while the firmware aims through the CV_TARGET look path and the
TARGET_STATE planner. It asserts that chicken mode holds the barrel within
1.2° of its world pitch (0.68° when merged, 4.01° with it switched off),
`desired_head_pitch` moves less than 0.1°, and the settled POSE `head_pitch`
(what the camera TF uses) matches the barrel within 1° (p95).
[MCBV3 base tilt](../firmware/MCBV3/README.md#base-tilt) owns the firmware
design.

#### Hosted fixture limits

The hosted fixture still replaces boot calibration and hardware polling; ADC returns
0. CAN frames arrive once per tick without arbitration or transmission delay.
MCU interrupts, instruction timing, calibration and physical homing remain
unvalidated. The `MCB3` pipe format is private fixture IPC, not the Jetson UART
contract. A shot records a successful native
indexer request, not measured projectile exit. `/mcb_emulator/shot` is a
`std_msgs/Header` stamped with that request's sim time.

Run the native control and real-bridge checks without gz:

```sh
colcon test --packages-select sim --ctest-args -R test_mcb
```

The compiled-firmware checks also cover idle-point aim hold after expiry,
`TARGET_STATE` aim and fire (still panel, unconverged fallback, confidence and
detection-age gates, the 20 ms request-to-exit latency), and that a held state
outranks the idle point. No old-format fallback: a 15-byte `CV_TARGET` and an
oversized `TARGET_STATE` are rejected.
See [firmware observations and timing-model limits](docs/panel-choice-2026-10-11.md#compiled-firmware-checks)
and the [fresh-build/live UART verification](docs/mcb-hosted-check-2026-10-11.md).

`CV_TARGET` is a 13-byte idle look point whose flags carry only the patrol
and hit-turn permissions (bits 1 and 2). The real bridge packs all four
combinations; compiled firmware then checks aim parsing, that idle points never
request shots, game-stage fire gating, patrol permission after expiry (idle
and `TARGET_STATE` bit 1) and hit-turn permission after damage. The retired
fire and patrol bits (0 and 3) are reserved. See the
[wire contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#cv_target-id1--idle-look-point)
and the dated [2026-10-11 firmware verification](docs/patrol-flag-2026-10-11.md).

The native tests skip if the binary is absent; build it first to test the MCB.
The bridge tests also need ROS and cover disabled/negative diagnostic
intervals. Pure wire-format behavior is covered by GTests.

## Native port map

| Former Python | C++ implementation |
| --- | --- |
| `test/localization/*` | `test/localization/localization_suite.cpp` (`localization_suite`, drift and EKF) |
| `test/cv/shot_hit_harness.py`, `test_shot_hit.py` | `test/cv/shot_hit_suite.cpp`, `include/sim/cv_bench.hpp` |
| `test/cv/estimation_harness.py`, `test_estimation.py`, `estimation_metrics.py` | `test/cv/estimation_suite.cpp`, `include/sim/cv_bench.hpp` |
| `test/cv/estimation_limits_data.py` | `include/sim/estimation_limits_data.hpp` |
| `test/e2e/*` | `test/e2e/e2e_suite.cpp`, `test/e2e/e2e_harness.cpp`, `include/sim/e2e_test_core.hpp` |
| `test/mcb/*`, `sim/mcb_firmware.py`, `sim/mcb_emulator/pty_link.py` | `test/cpp/test_mcb_firmware.cpp`, `test_mcb_bridge_pty.cpp`, `include/sim/mcb_firmware.hpp` (also used by the gz system) |
| `sim/mcb_emulator/protocol.py` | `include/sim/mcb_protocol.hpp`, `src/mcb_protocol.cpp` |
| `sim/combat.py`, `sim/match_scenario.py` | `src/combat.cpp`, `src/match_scenario.cpp` (also used by `match_environment`) |
| `sim/suite_timing.py`, `sim/parent_death.py` | `src/suite_timing.cpp`, `src/process.cpp` |
| `sim/auto_explore.py` Gazebo helpers, `sim/odometry.py` | `include/sim/gazebo_helpers.hpp`, `include/sim/target_odometry.hpp` |
| `sim/display.py` probe, `sim/cv_target_emulator.py` constants | `src/display_probe.cpp`, `include/sim/cv_model_constants.hpp` |
| Python unit tests and `conftest.py` fixtures | `test/cpp/*`, native suite environments and value-parameterized cases |
| `tools/{check_bench_log,compare_runs,estimation_limits,shot_floors,rf2o_quality,rviz_to_foxglove}.py` | matching `tools/*.cpp`, installed as `ros2 run sim <name>` |

`suite_exit.py` creates ROS launch events synchronously, `display.py` calls the
native probe from launch, and `auto_explore.py` supplies the launch spawn
heading. These small adapters remain Python because the launch API requires
Python callables and constants. `launch/` and its ament lint tests also remain.
The native `suite_exit` tests exercise successful, failed and collection-style
child exit codes through the real launch service.

#### Firmware behaviour and historical results (`mcb_parked`)

Current firmware uses corrected `getX/getY` for navigation and raw
`getAimX/getAimY` for POSE and gimbal aim. `RELOCALIZE` updates only the
navigation offset; raw POSE remains unchanged. The current wire contract is
owned by [UART_PROTOCOL message types](../ros2_dji_serial_bridge/UART_PROTOCOL.md#message-types).
The bullets and measurements below describe dated earlier behavior.

Where the firmware and `UART_PROTOCOL.md` disagree is listed, with
MCBV3 file:line, in `../ros2_dji_serial_bridge/README.md` "Where the
firmware stands". Behaviour that isn't a wire gap but changes what `mcb_parked` can
score (paths under `MCB-project/src/`):

- It aims from the held `TARGET_STATE` (state age under 0.5 s), planning with
  `AimPlanner` every 25 ms, then at an idle `CV_TARGET` for 200 ms after it
  arrives: the field bearing from its odometry less the start's yaw (the IMU's
  zero), pitch from `Reticle::solveForPitch`. Idle points never fire. Before
  the first frame it doesn't aim; `CvTarget{}`'s default flags patrol
  ([wire contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#target_state-id7--tracked-enemy-armor-model)).
- Current field-frame aim and pitch-height handling are documented in
  [firmware coordination](../ros2_dji_serial_bridge/README.md#where-the-firmware-stands).
  The old ground-z/pivot-z mismatch is fixed in pinned MCBV3 `nightly`.
- One `tryShootOnce` per planned fire, `request_delay_ms` after the plan
  (`max(0, alignment + max(latency, min delay) - 20 ms)`); the previous
  `delay_ms - 80` wire timing (and its 20 Hz cap from the indexer's 50 ms
  minimum) no longer exists, since no fire request crosses the wire.
- Historically, `RELOCALIZE` moved odometry at once, anywhere, any HP
  (`JetsonSubsystem.cpp:76-81`). The firmware has no onboard route,
  RFID relocalize or stuck timer any more.
- With an expired aim it patrols only if the last frame set
  `TYPE_C_BASED_PATROL`. A hit turn with `TURN_TO_HIT` set can override an
  idle point but never a held target state; see [firmware coordination](../ros2_dji_serial_bridge/README.md#where-the-firmware-stands).
- The sentry follows `waypoint_nav`'s NAV_GOALs through the firmware's
  `AutoDriveCommand`, which the normal right switch schedules. It holds a
  field quarter turn while travelling and spins only at a goal; under RMUL
  3v3 it holds still before the countdown and spins in place during it. The
  `mcb_drive` and `mcb_match` stages arm it after bring-up; the simulator
  controls the surrounding ghosts and referee inputs.

[October 3 parked results](docs/mcb-parked-results-2026-10-03.md) record the earlier experiments.

### Field route (`mcb_route`)

```bash
tools/run_suite.sh mcb_route headless:=true backend:=hosted route_team:=red
```

The firmware drives [nav_pkg's route](../nav_pkg/README.md) alone on the field:
the opponent waits outside it, hidden from the detector. Two games without a
restart cover the advance, an HP retreat, the retreat/advance hysteresis, and a
retreat from inside the doorway. Between games the harness carries the robot
home with `set_pose` while the drive is stopped. `route_team:=` picks the start
(default `blue`), `pytest_args:="--chassis-power 240"` replaces the 80 W referee
limit.

`nav_planner:=nav2` drives the same games on Nav2's plans instead
([nav_pkg](../nav_pkg/README.md#nav2-planner)), then once more from mid-field, where the
fixed route gives no goal. It also fails if the robot falls back to the fixed route or
the 95th percentile planning time reaches 100 ms, in wall time from request to reply over the
accepted plans. Every goal must be the next corner of the plan in `stack.log`, sent within
`corner_tolerance_m` plus 0.35 m in truth of the one before it. Last it kills the planner on
the move in the far half, where the fixed route is out of reach, and orders a retreat: the
robot must be at rest within 4 s and 2.2 m, then stay within 0.3 m for 10 s. To compare the
planners, repeat each with the same `amcl_seed:=` values and compare `trips` in the reports.

The suite requires lockstep, settling at both route ends, on the fixed route no skipped
waypoint and each passed one within its tolerance plus 0.35 m in truth, and at least
10 mm between the chassis footprint (collision meshes, gimbal as a 0.265 m disc)
and the field mesh. More than 1% missing truth samples also fails.
The footprint must also stay out of the zones `planning_map.yaml` lists for its team, and as far
from its bucket as from a wall; gz has neither.
`route_report.jsonl` holds the minimum clearance, the largest navigation and
`map->root` errors, spin and stall time on the doorway leg, the time of each trip, the
real-time factor and `first_4m_s`; `route_trace.jsonl` holds the 20 Hz samples.

The board backend isn't validated over both games. On code from before this
branch was rebased, game 1 passed on Renode, game 2 failed after the carry
between games, and the run was cut off at 240 minutes.

### Driving and combat diagnostics (`mcb_drive`)

```bash
ros2 launch sim e2e.launch.py stage:=mcb_drive
```

The sentry and opponent use the [team starts and boot heading](#the-world-frame).
After bring-up the scorer
arms the firmware's `AutoDriveCommand`, which follows the robot stack's
[waypoint navigation](../nav_pkg/README.md); the firmware's own controller
emits CAN motor commands applied as forces in gz. `match_environment`
supplies only ghost routes and combat inputs. It publishes no chassis
velocity or reference route for our robot.

`backend:=renode` is the default and uses the normal board ELF.
`backend:=hosted` explicitly selects the faster fixture, whose remote switches
now follow the same stop/simple and aim/fire selections. Startup holds drive
in centred manual mode. At stage arm the right switch selects auto-drive.
The left switch stays MID until every robot's truth root enters the estimated
field-centre fight zone, then switches UP to enable automatic aim/fire.
Referee stage is IN_GAME so the firmware can advance waypoints during approach.
The real AMCL + rf2o + EKF stack remains in the loop.

`segments.json` reports hit rates and the measured failing hop per segment,
checked down the hit path: no shots, tracked panel error (`mcb_match` only, from
`miss_breakdown`), head-TF stamps, then the gimbal off its setpoint
(`backend:=hosted` only). `unmeasured_hops` lists those without data. Fused navigation and localization errors are
frame-specific diagnostics; raw `odom` remains the aiming frame. `shots.jsonl`
records head-TF and gimbal errors at fire time. `route.jsonl` also
samples truth displacement, speed and spin when no shots fire. Stages measure
firmware approach, driving, spinning and parked motion, not a scripted
straight/corner route; there is no scripted route-error metric for firmware
auto-drive.

These map-frame and navigation errors are in `poses.jsonl` only; shot and state records
leave them out so two runs' files compare equal (AMCL is not run-to-run identical).
`navigation_error_m` compares local `nav_odom->root` with field truth;
`localization_error_m` measures the globally corrected `map->root` pose and
therefore includes `map->nav_odom`. Navigation error describes field alignment
of dead reckoning, not globally localized navigation accuracy. These frames
coincide only at initialization. Logged xy positions, map correction and
lookup errors support checking frame composition and missing stamped
transforms directly. Pose scoring retries an unavailable transform at the
original capture stamp for at most one simulated second. `pose_score_delay_s`
records the delay; terminal gaps retain null errors and the lookup exception.
Latest TF is never substituted, and failed native checks remain failures.

A diagnostic-tier pass means nodes and clock remained live, the firmware
translated and rotated, every robot reached the configured centre zone,
stamped localization data existed, and a low hit rate named a measured failing
hop, as allowed in E2E_PLAN. `mcb_drive` also fails when its native total hit
count is zero, even with complete diagnostics; per-segment diagnostics remain
available. These checks establish diagnostic completion, not combat accuracy.
It does **not** mean combat accuracy passed: floors need repeated valid
runs, and current moving runs expose tracking and gimbal misses.
The spawn coordinates are sim configuration, not surveyed starting zones.
[Board-stage verification](docs/mcb-auto-drive-2026-10-12.md) records clean
parked, drive and match runs, the focused CAN/gz check, and accuracy limits.

### Four-robot center fight (`mcb_match`)

```bash
ros2 launch sim e2e.launch.py stage:=mcb_match headless:=true
```

Two blue and two red robots leave their respective spawns on separate
field-safe routes. All four use the [sentry model and team visuals](#team-look).
`sentry` (blue) and `opponent_0` (red) wear the Sentry turret sticker.
`ally_0` (blue) and `opponent_1` (red) wear the Standard No. 3 sticker.
The role stickers are display labels. The firmware referee IDs still use 7/107.
Both ghost lanes leave together so the all-robots-ready
firing gate can open during the Sentry's final drive
leg. Once the Sentry slows near the centre, the fixture holds its chassis
for 0.5 seconds in centred manual mode while scoring
continues, then returns it to firmware waypoint/spin control. The three
ghosts spin and use a truth-fed aimer with seed 2026,
0.015 rad Gaussian aim noise, and a 2 Hz fire rate. The selector sees both
red opponents and the blue ally. Only our robot runs the real CV stack.

The scorer advances 23 m/s ballistic shots under gravity against the field
mesh, chassis hulls and canted armor. Ghosts use the sentry collision hull
shrunk horizontally to `combat::kGhostHullScale` (0.65), the largest tested
scale that hides no part of any armor panel within +-45 degrees (E27 R42; 0.75
hid half of `armor_0`). It includes the physical muzzle velocity
at launch, including chassis motion. 23 m/s matches the checked-out sentry
firmware ballistic solver; the E2E Jetson planner uses the same value. Sentry
shots leave 0.024 rad below the bore, the sentry's `SHOT_PITCH_DOWN_BIAS`
the firmware aims against (`combat::kShotPitchDownBias`); the ghosts' truth-fed
aimers shoot along the bore. Air drag is not modelled: the firmware's 0.02/m
adds about 2% to a 2 m flight. The
first impact absorbs the shot. An enemy armor contact requires more than
12 m/s relative normal speed and the exposure cone. The referee credits
contacts on live enemies outside the panel's 50 ms dead time. Each robot
starts with 400 HP and loses 20 HP on a credited hit. Same-team contacts deal
no damage. At zero HP, the fixture darkens the armor, suppresses its panel
detections, and stops the robot's motion and firing. Its hull and armor
still absorb shots. Referee HP, team, stage,
time and hurt panel feed the firmware's referee UART parser;
the test checks HP and team return through `REF_SYS` on the Jetson UART.

<a id="referee-hud"></a>
In Gazebo, a camera-facing referee HUD floats above each robot. A team-colour
badge carries the role sticker, and a bar and digits show the remaining HP.
At 0 HP the gauge empties and the badge dims. Pass `referee_hud:=false` to
hide the overlay while keeping the chassis lights.

The HUD reads `/sim/match/referee`, the robots' Gazebo poses and the GUI
camera pose. `rviz/e2e-gz.config` loads the marker renderer. The display and
Light Indicator consume the same referee HP.

`match.json` reports Sentry referee credits and valid enemy panel contacts by
segment, alongside motion, localization error and HP. The geometric contact
rate counts contacts on live enemy panels before applying the 50 ms rule.
Its denominator excludes shots launched after all enemies were defeated
and first contacts with defeated robots. The report records both exclusions,
all-robot and Sentry-only friendly contacts, damage taken and shots by robot.
`shots.jsonl` records first impacts and their rulings, with HP after each impact.
`detections.jsonl` records each truth frame's capture stamp and published class IDs.
The approach checks routing with firing disabled. Drive, parked and spin each
require accuracy attempts. Any missing segment or zero-attempt segment fails
as a scenario error. The existing 10% diagnostic threshold uses the
geometric contact rate. Accuracy floors, repeated-run
spread and standalone-versus-sequence equivalence are tracked in
[ROADMAP A](../docs/ROADMAP.md#a-acceptance-details).

#### Combat visuals

With a Gazebo window open, each launcher exit in `mcb_match`, `mcb_drive` and
`mcb_parked` draws one fluorescent green-yellow ball
([ARCC BS27 S48](../docs/ARCC_2026_SENTRY_CONTEXT.md#armor-geometry-and-building-limits)). It
follows the stage's shot geometry up to contact or the flight limit. The
17 mm ball scales up with camera distance to stay visible.
Pass `projectile_balls:=false` to hide balls.

The match display advances the ball with the latest checked ballistic segment.
The display holds a short flight's marker for at least 40 ms of sim time
and 100 ms of wall time after Gazebo accepts it into the render queue.
The scorer starts a 150 ms blink when it credits a hit. Drive and parked use
the diagnostic's selected panel and crossing time for the ball endpoint.
Pass `armor_hit_blinks:=false` to disable hit blinks. The match environment
owns all match armor lighting and darkens defeated robots with either setting.

Projectile markers and armor material requests run on separate workers.
Markers expire if delivery stops. The workers clear their effects on a
clock rewind and release temporary blinks when the scorer exits. Both launch
and direct suite runs skip these workers if no display is available or
headless mode is requested.

#### Encounters and shot miss breakdown

`run_suite.sh mcb_match` forwards `amcl_seed`, `red_delay_s` (the red robots' scripted
routes and spin-up start this much later), `detector_seed` and `detector_noise`
(`true`: the estimation bench's D435 ray noise, [ray model](#target-driver--cv-target-emulator)) to the stack
it starts, so repeated runs can be distinct encounters. Same arguments give the same
shots.

<a id="shot-miss-breakdown"></a>
Each Sentry shot's `miss_breakdown` in `shots.jsonl` splits its miss at the front panel
it passed nearest into right/up metres of that panel, each part carried along the shot's
path into the panel's plane (plus its normal offset), for the target the held
TARGET_STATE was nearest at its stamp: `tracker` (the held state carried to the crossing
by the MCB's model, against truth at the stamp carried the same way), `prediction`
(that model's truth against the real crossing) and `aim` (the shot against the held
model), which sum to `miss`. It also records the state's age, flight time, centre,
velocity, spin and phase error against truth at the stamp.

Detector occlusion, non-chassis appendage blockers, ghost launcher heat, ammo and respawn
are not modeled; live commitments are in [A-model](../docs/ROADMAP.md#a-acceptance-details). Hurt-panel feedback is supplied, but the firmware's
`delta_angle_got_hit_in` response has separate
[hosted/Renode injected-hit verification](docs/t31-hit-contract-2026-10-14.md#targeted-validation).

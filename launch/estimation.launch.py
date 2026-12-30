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

"""
Estimation bench: target_tracker's TargetState against the truth, no gz.

`ros2 launch sim estimation.launch.py [speeds:='0.5 1'] [blackout:=true]`.
bench_world (C++, one lockstep loop) is the clock, the phantom target, our
chassis and head, /dji_serial_bridge/pose, the head controller and the detections off our
head's camera. target_selector and target_tracker build the raw TargetState;
target_manager feeds mcb_aim_standin, which aims through bench_world's controller.
Nothing fires. The C++ estimation harness scores each state at its stamp.
Stops when the tests finish; Ctrl-C stops everything. `run_tests:=false`
brings up the stack alone.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sim.dds_switch import FOXGLOVE_DEFAULT
from sim.display import display_error
from sim.suite_exit import finish_suite, leave_sigint_to_launch, suite_command


def _is_true(context, name):
    return context.launch_configurations[name].lower() in ('true', '1', 'yes')


STANDIN_CLOCK = '/bench/standin_clock'


def cv_node(executable, package='thornbots_pkg', remappings=None, **params):
    return Node(package=package, executable=executable, name=executable.removesuffix('.py'),
                output='screen', parameters=[{'use_sim_time': True, **params}],
                remappings=remappings)


def roi_depth_params(cfg, network_size):
    """
    Return roi_depth_node's parameters for bench_world's rendered frames.

    The node answers no frame until it has both extrinsics, and bench_world holds
    the world for that answer. Its depth is already aligned to colour: identity.
    """
    return {'input_mode': 'armor_keypoints', 'exact_stamp_sync': True,
            'depth_ns': '/depth', 'color_ns': '/color',
            'network_width': network_size, 'network_height': network_size,
            'color_width': int(cfg['image_width']), 'color_height': int(cfg['image_height']),
            'plate.light_bar_spacing_m': 0.1258, 'plate.light_bar_length_m': 0.060,
            'extrinsics.rotation': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            'extrinsics.translation': [0.0, 0.0, 0.0]}


def _require_aim_standin():
    # Built from the firmware checkout's AimPlanner; absent without it.
    exe = os.path.join(get_package_prefix('sim'), 'lib', 'sim', 'mcb_aim_standin')
    if not os.path.exists(exe):
        raise RuntimeError('mcb_aim_standin is missing: build sim with firmware/MCBV3 '
                           'checked out (README "MCB aim stand-in")')


def _stack(context):
    _require_aim_standin()
    cfg = context.launch_configurations
    if cfg['cv_source'] == 'images':
        if not os.path.isfile(cfg['model_onnx']):
            raise RuntimeError(f"images mode ONNX model not found: {cfg['model_onnx']}")
        import onnxruntime as ort
        inputs = ort.InferenceSession(
            cfg['model_onnx'], providers=['CPUExecutionProvider']).get_inputs()
        if (len(inputs) != 1 or inputs[0].name != 'images' or
                len(inputs[0].shape) != 4 or inputs[0].shape[:2] != [1, 3] or
                not isinstance(inputs[0].shape[2], int) or inputs[0].shape[2] <= 0 or
                inputs[0].shape[2] != inputs[0].shape[3]):
            raise RuntimeError('model input images must have fixed shape [1,3,N,N]')
        network_size = inputs[0].shape[2]
    if 'emit_normal' in cfg:
        raise RuntimeError('emit_normal is gone: use normal_model:=none|analytic|node')
    if float(cfg['normal_flip_probability']) > 0.0 and cfg['normal_model'] != 'analytic':
        raise RuntimeError('normal_flip_probability needs normal_model:=analytic')
    headless = _is_true(context, 'headless') or display_error() is not None
    camera_latency = float(cfg['camera_latency_s'])
    # rate 0: as fast as the nodes under test keep up (bench_world's gates).
    world = {'rate': max(0.0, float(cfg['real_time_factor'])),
             'clock_step_s': float(cfg['clock_step_s']),
             'pace_slack_s': float(cfg['pace_slack_s']),
             'camera_latency_s': camera_latency,
             'yaw_bearing_damping': float(cfg['yaw_bearing_damping']),
             'seed': int(cfg['seed']),
             'standin_clock_topic': STANDIN_CLOCK,
             # odom_tf_broadcaster's and robot_state_publisher's moving frames.
             'tf_ack_frames': ['root', 'head_pitch'],
             'start_paused': _is_true(context, 'start_paused'),
             'cv_source': cfg['cv_source'],
             'horizontal_fov': (float(cfg['image_horizontal_fov'])
                                if cfg['cv_source'] == 'images' else 1.5184),
             **({'image_width': int(cfg['image_width']),
                 'image_height': int(cfg['image_height']),
                 'image_observer_ack_topic': cfg['image_observer_ack_topic']}
                if cfg['cv_source'] == 'images' else {}),
             'face_variant': cfg['face_variant'],
             'normal_model': cfg['normal_model'],
             'normal_keypoint_px_std': float(cfg['normal_keypoint_px_std']),
             'normal_yaw_std_floor_rad': float(cfg['normal_yaw_std_floor_rad']),
             'normal_flip_probability': float(cfg['normal_flip_probability'])}

    # TF chain only. The enable_*:=false args skip auto.launch.py's copies
    # of the CV nodes below, and localization_mode:=none skips map_server/amcl.
    robot_tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('thornbots_pkg'), 'launch', 'auto.launch.py')),
        launch_arguments={
            'real_hardware': 'false', 'localization_mode': 'none', 'use_rf2o': 'false',
            'enable_cv_target_bridge': 'false', 'enable_target_selector': 'false',
            'enable_target_tracker': 'false',
            'enable_target_manager': 'false',
        }.items())

    # Sim stamps /dji_serial_bridge/pose at the true sample time, so no pose latency to undo.
    tracker = {'camera_latency_s': float(cfg['tracker_camera_latency_s'] or camera_latency),
               'pose_latency_s': 0.0,
               # bench_world waits on it so the tracker's now() repeats run to run.
               'clock_ack_topic': '/cv/tracker/clock_ack',
               # Emulator detections go out 60 ms after capture: wait for TF past the
               # query, since tf2 returns a sample exactly at it or slerps at ratio 0
               # (not bit-exact) by whether the next has arrived. Images mode holds the
               # world at the frame, so no newer sample can arrive and none is waited for.
               'tf_lookahead_s': 0.001 if cfg['cv_source'] == 'emulator' else 0.0,
               'target_state_none_topic': '/cv/manager/input_ack',
               'confidence_decay_tau_s': float(cfg['confidence_decay_tau_s'])}
    for name in ('process_noise_accel', 'process_noise_radius', 'panel_radius_m',
                 'radius_prior_std'):
        if cfg[name]:
            tracker[name] = float(cfg[name])
    tracker['log_innovations'] = _is_true(context, 'log_innovations')
    if cfg['use_measured_normal']:
        tracker['use_measured_normal'] = _is_true(context, 'use_measured_normal')
    actions = [
        # The world is its own clock, so no use_sim_time.
        Node(package='sim', executable='bench_world', name='bench_world', output='screen',
             parameters=[world]),
        robot_tf, cv_node('target_selector'), cv_node('target_tracker', **tracker),
        cv_node('target_manager', state_ack_topic='/cv/manager/input_ack',
                consumer_ack_topic='/cv/target/managed_ack',
                target_state_none_topic='/cv/manager/no_send',
                # bench_world waits on each decision tick, so timer sends repeat run to run.
                tick_ack_topic='/target_manager/tick_ack',
                confidence_decay_tau_s=float(cfg['confidence_decay_tau_s'])),
        # The MCB's planner stands in: aim only, nothing fires.
        # Its own /clock, which bench_world sends first each step (STANDIN_CLOCK).
        cv_node('mcb_aim_standin', package='sim', remappings=[('/clock', STANDIN_CLOCK)],
                fire_enabled=False,
                tick_topic='/cv/target/tick', state_ack_topic='/cv/target/managed_ack'),
    ]
    if cfg['cv_source'] == 'images':
        actions += [
            cv_node('onnx_armor_inference.py', package='sim', model_onnx=cfg['model_onnx'],
                    confidence_threshold=float(cfg['image_confidence_threshold'])),
            cv_node('roi_depth_node_exe', package='roi_depth_query',
                    **roi_depth_params(cfg, network_size)),
        ]
    if not headless:
        actions.append(cv_node('target_state_markers', package='sim'))
        actions.append(Node(
            package='sim', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', os.path.join(get_package_share_directory('sim'), 'rviz',
                                          'estimation.rviz')],
            parameters=[{'use_sim_time': True}]))
    if _is_true(context, 'run_tests'):
        actions += _tests(context)
    return actions


def _tests(context):
    cfg = context.launch_configurations
    cmd = [*suite_command('estimation_suite'), '--external-stack',
           '--real-time-factor', cfg['real_time_factor'],
           '--panel-layout', cfg['panel_layout'], '--target-path', cfg['target_path'],
           '--shooter-speed', cfg['shooter_speed'], '--chassis-spin', cfg['chassis_spin'],
           '--camera-latency', cfg['camera_latency_s']]
    if cfg['cv_source'] == 'images':
        cmd.append('--images')
    speeds = cfg['speeds'].replace(',', ' ').split()
    if speeds:
        cmd += ['--shot-speeds', ','.join(speeds)]
    yaws = cfg['stationary_yaws'].replace(',', ' ').split()
    if yaws:
        cmd += ['--stationary-yaws', ','.join(yaws)]
    for arg, opt in (('duration', '--shot-duration'), ('log_dir', '--log-dir')):
        if cfg[arg]:
            cmd += [opt, cfg[arg]]
    for arg in ('skip_stationary', 'only_stationary', 'blackout', 'headless'):
        if _is_true(context, arg):
            cmd.append('--' + arg.replace('_', '-'))
    cmd += cfg['pytest_args'].split()

    tests = ExecuteProcess(cmd=cmd, name='estimation_tests', output='screen')
    done = RegisterEventHandler(OnProcessExit(
        target_action=tests,
        on_exit=lambda event, context: finish_suite(event, context, 'estimation')))
    return [tests, done]


def _foxglove():
    # launch/foxglove.launch.py; it stands down if the port is taken.
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sim'), 'launch', 'foxglove.launch.py')),
        condition=IfCondition(LaunchConfiguration('foxglove')))


def generate_launch_description():
    args = [
        DeclareLaunchArgument('cv_source', default_value='emulator',
                              choices=['emulator', 'images']),
        DeclareLaunchArgument('image_horizontal_fov', default_value='1.204277',
                              description='images camera horizontal field of view (radians)'),
        DeclareLaunchArgument('image_observer_ack_topic', default_value='',
                              description='optional frame observer acknowledgement topic'),
        DeclareLaunchArgument('image_width', default_value='960'),
        DeclareLaunchArgument('image_height', default_value='540'),
        DeclareLaunchArgument('image_confidence_threshold', default_value='0.1',
                              description='image-bench detection confidence threshold'),
        DeclareLaunchArgument('model_onnx', default_value=os.path.join(
            os.environ.get('ISAAC_ROS_WS', '/workspaces/isaac_ros-dev'),
            'isaac_ros_assets/models/yolo26/yolo26s_26_midseason_v4.onnx'),
                              description='ONNX model for images mode'),
        DeclareLaunchArgument('face_variant', default_value='sticker',
                              choices=['sticker', 'dotmatrix']),
        DeclareLaunchArgument('confidence_decay_tau_s', default_value='0.60'),
        DeclareLaunchArgument('run_tests', default_value='true',
                              description='false: bring up the stack only'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='skip rviz2'),
        DeclareLaunchArgument('real_time_factor', default_value='0',
                              description='sim seconds per wall second; 0 = as fast '
                                          'as the stack keeps up'),
        DeclareLaunchArgument('clock_step_s', default_value='0.005',
                              description="bench_world's /clock period (s)"),
        # 0.02 failed 1-4 slow spinning cells a run once the C++ tracker let
        # the bench reach ~27x; 0.005 passes at ~20x (2026-09-28).
        DeclareLaunchArgument('pace_slack_s', default_value='0.005',
                              description='how far (s) sim time may run past the '
                                          'scorer at real_time_factor:=0'),
        DeclareLaunchArgument('speeds', default_value='',
                              description="target speeds (m/s), e.g. '0.5 1'; "
                                          'empty = the aiming bench sweep'),
        DeclareLaunchArgument('duration', default_value='',
                              description='sim-time seconds scored per case'),
        DeclareLaunchArgument('target_path', default_value='lateral',
                              choices=['lateral', 'radial', 'diagonal'],
                              description='across the view, down the camera ray, or both'),
        DeclareLaunchArgument('shooter_speed', default_value='0.0',
                              description='our chassis speed (m/s), bouncing along y'),
        DeclareLaunchArgument('chassis_spin', default_value='0.0',
                              description='our chassis spin (rad/s, CCW) under the '
                                          'world-held head; the firmware spins at 9'),
        DeclareLaunchArgument('yaw_bearing_damping', default_value='0.0',
                              description="the yaw bearing's drag on the head "
                                          '(N m s/rad), unmeasured'),
        DeclareLaunchArgument('start_paused', default_value=LaunchConfiguration('run_tests'),
                              description='hold /clock at 0 until the scorer enables '
                                          '/bench/pacing (default: run_tests)'),
        DeclareLaunchArgument('seed', default_value='0',
                              description="bench_world's noise key: a run replays "
                                          'with the same seed; vary it to sample noise'),
        DeclareLaunchArgument('blackout', default_value='false',
                              description='drop every detection 0.3 s in each 2 s'),
        DeclareLaunchArgument('camera_latency_s', default_value='0.0',
                              description="cv_target_emulator's late stamp (s), and "
                                          "target_tracker's camera_latency_s unless "
                                          'tracker_camera_latency_s says otherwise'),
        DeclareLaunchArgument('tracker_camera_latency_s', default_value='',
                              description="target_tracker's camera_latency_s; empty = "
                                          'camera_latency_s'),
        DeclareLaunchArgument('process_noise_accel', default_value='',
                              description="target_tracker's process_noise_accel (m/s^2); "
                                          'empty = its default'),
        DeclareLaunchArgument('process_noise_radius', default_value='',
                              description="target_tracker's process_noise_radius (m/sqrt(s)); "
                                          'empty = its default'),
        DeclareLaunchArgument('panel_radius_m', default_value='',
                              description="target_tracker's panel_radius_m (m); "
                                          'empty = its default'),
        DeclareLaunchArgument('radius_prior_std', default_value='',
                              description="target_tracker's radius_prior_std (m); "
                                          'empty = its default'),
        DeclareLaunchArgument('log_innovations', default_value='false',
                              description='log target_tracker innovation diagnostics'),
        DeclareLaunchArgument('normal_model', default_value='none',
                              choices=['none', 'analytic', 'node'],
                              description="bench_world's plate normals (has_normal). none; "
                                          'analytic: a noisy normal, no flip check; node: '
                                          "roi_depth_node's solver, withheld when ambiguous"),
        DeclareLaunchArgument('normal_keypoint_px_std', default_value='1.0',
                              description="keypoint pixel noise behind normals' yaw std "
                                          "(roi_depth_node's model), with a normal_model"),
        DeclareLaunchArgument('normal_yaw_std_floor_rad', default_value='0.03',
                              description="floor on normals' yaw std (rad), with a normal_model"),
        DeclareLaunchArgument('normal_flip_probability', default_value='0.0',
                              description="chance a normal is IPPE's mirrored solution, "
                                          'with normal_model:=analytic'),
        DeclareLaunchArgument('use_measured_normal', default_value='',
                              description="target_tracker's use_measured_normal; empty: default"),
        DeclareLaunchArgument('panel_layout', default_value='both',
                              choices=['flat', 'staggered', 'both']),
        DeclareLaunchArgument('skip_stationary', default_value='false'),
        DeclareLaunchArgument('only_stationary', default_value='false'),
        DeclareLaunchArgument('stationary_yaws', default_value='',
                              description='extra still targets turned this far (deg), e.g. '
                                          "'10 20 30'; measurements only, no limits"),
        DeclareLaunchArgument('log_dir', default_value='',
                              description='where estimation.jsonl and '
                                          'estimation_states.jsonl go'),
        DeclareLaunchArgument('foxglove', default_value=FOXGLOVE_DEFAULT,
                              description='Foxglove bridge on :8765'),
        DeclareLaunchArgument('pytest_args', default_value='',
                              description="extra gtest args, e.g. '--gtest_filter=*flat*'"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=leave_sigint_to_launch),
                                     OpaqueFunction(function=_stack), _foxglove()])

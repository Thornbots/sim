# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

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
import yaml


def _is_true(context, name):
    return context.launch_configurations[name].lower() in ('true', '1', 'yes')


STANDIN_CLOCK = '/bench/standin_clock'


def cv_node(executable, package='thornbots_pkg', remappings=None, **params):
    return Node(package=package, executable=executable, name=executable.removesuffix('.py'),
                output='screen', parameters=[{'use_sim_time': True, **params}],
                remappings=remappings)


def _pair(cfg, spacing, length):
    given = [cfg[spacing], cfg[length]]
    if any(given) and not all(given):
        raise RuntimeError(f'give both {spacing} and {length}, or neither')
    return tuple(float(v) for v in given) if all(given) else None


def armor_geometry():
    path = os.path.join(get_package_share_directory('roi_depth_query'), 'config',
                        'armor_geometry.yaml')
    with open(path) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def plate_params(cfg):
    node = armor_geometry()
    bars = _pair(cfg, 'plate_bar_spacing_m', 'plate_bar_length_m') or (
        node['plate.light_bar_spacing_m'], node['plate.light_bar_length_m'])
    real = _pair(cfg, 'plate_real_bar_spacing_m', 'plate_real_bar_length_m') or (0.0, 0.0)
    assumed = cfg['normal_assumed_px_std'] or node['normal_yaw_px_std']
    return {'normal_bar_spacing_m': bars[0], 'normal_bar_length_m': bars[1],
            'normal_real_bar_spacing_m': real[0], 'normal_real_bar_length_m': real[1],
            'normal_assumed_px_std': float(assumed)}


def roi_depth_params(cfg, network_width, network_height):
    return {'input_mode': 'armor_keypoints', 'exact_stamp_sync': True,
            'depth_ns': '/depth', 'color_ns': '/color',
            'network_width': network_width, 'network_height': network_height,
            'color_width': int(cfg['image_width']), 'color_height': int(cfg['image_height']),
            **armor_geometry(),
            'extrinsics.rotation': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            'extrinsics.translation': [0.0, 0.0, 0.0]}


def _require_aim_standin():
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
                not all(isinstance(n, int) and n > 0 for n in inputs[0].shape[2:])):
            raise RuntimeError('model input images must have fixed shape [1,3,height,width]')
        network_height, network_width = inputs[0].shape[2:]
    if 'emit_normal' in cfg:
        raise RuntimeError('emit_normal is gone: use normal_model:=none|analytic|node')
    if float(cfg['normal_flip_probability']) > 0.0 and cfg['normal_model'] != 'analytic':
        raise RuntimeError('normal_flip_probability needs normal_model:=analytic')
    headless = _is_true(context, 'headless') or display_error() is not None
    camera_latency = float(cfg['camera_latency_s'])
    world = {'rate': max(0.0, float(cfg['real_time_factor'])),
             'clock_step_s': float(cfg['clock_step_s']),
             'pace_slack_s': float(cfg['pace_slack_s']),
             'camera_latency_s': camera_latency,
             'yaw_bearing_damping': float(cfg['yaw_bearing_damping']),
             'seed': int(cfg['seed']),
             'standin_clock_topic': STANDIN_CLOCK,
             'tf_ack_frames': ['root', 'head_pitch'],
             'start_paused': _is_true(context, 'start_paused'),
             'cv_source': cfg['cv_source'],
             'horizontal_fov': (float(cfg['image_horizontal_fov'])
                                if cfg['cv_source'] == 'images' else 1.5184),
             **({'image_width': int(cfg['image_width']),
                 'image_height': int(cfg['image_height']),
                 'image_observer_ack_topic': cfg['image_observer_ack_topic']}
                if cfg['cv_source'] == 'images' else {}),
             'detector_stats': cfg['detector_stats'],
             'detector_confidence': float(cfg['detector_confidence']),
             'face_variant': cfg['face_variant'],
             'normal_model': cfg['normal_model'],
             'normal_keypoint_px_std': float(cfg['normal_keypoint_px_std']),
             **plate_params(cfg),
             'normal_yaw_std_floor_rad': float(cfg['normal_yaw_std_floor_rad']),
             'normal_flip_probability': float(cfg['normal_flip_probability'])}

    robot_tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('thornbots_pkg'), 'launch', 'auto.launch.py')),
        launch_arguments={
            'real_hardware': 'false', 'localization_mode': 'none', 'use_rf2o': 'false',
            'enable_cv_target_bridge': 'false', 'enable_target_selector': 'false',
            'enable_target_tracker': 'false',
            'enable_target_manager': 'false',
        }.items())

    tracker = {'camera_latency_s': float(cfg['tracker_camera_latency_s'] or camera_latency),
               'pose_latency_s': 0.0,
               'clock_ack_topic': '/cv/tracker/clock_ack',
               # Images mode holds the world at the frame, so newer TF never arrives.
               'tf_lookahead_s': 0.001 if cfg['cv_source'] == 'emulator' else 0.0,
               'target_state_none_topic': '/cv/manager/input_ack',
               'confidence_decay_tau_s': float(cfg['confidence_decay_tau_s'])}
    for name in ('process_noise_accel', 'process_noise_radius', 'panel_radius_m',
                 'radius_prior_std'):
        if cfg[name]:
            tracker[name] = float(cfg[name])
    tracker['log_innovations'] = _is_true(context, 'log_innovations')
    tracker['use_measured_normal'] = _is_true(context, 'use_measured_normal')
    actions = [
        # No use_sim_time: it is the clock.
        Node(package='sim', executable='bench_world', name='bench_world', output='screen',
             parameters=[world]),
        robot_tf, cv_node('target_selector'), cv_node('target_tracker', **tracker),
        cv_node('target_manager', state_ack_topic='/cv/manager/input_ack',
                consumer_ack_topic='/cv/target/managed_ack',
                target_state_none_topic='/cv/manager/no_send',
                tick_ack_topic='/target_manager/tick_ack',
                confidence_decay_tau_s=float(cfg['confidence_decay_tau_s'])),
        cv_node('mcb_aim_standin', package='sim', remappings=[('/clock', STANDIN_CLOCK)],
                fire_enabled=False,
                tick_topic='/cv/target/tick', state_ack_topic='/cv/target/managed_ack'),
    ]
    if cfg['cv_source'] == 'images':
        actions += [
            cv_node('onnx_armor_inference.py', package='sim', model_onnx=cfg['model_onnx'],
                    confidence_threshold=float(cfg['image_confidence_threshold'])),
            cv_node('roi_depth_node_exe', package='roi_depth_query',
                    **roi_depth_params(cfg, network_width, network_height)),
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


def _list(value):
    items = value.replace(',', ' ').split()
    return [] if items == ['none'] else items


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
    yaws = _list(cfg['stationary_yaws'])
    if yaws:
        cmd += ['--stationary-yaws', ','.join(yaws)]
    cmd += ['--normal-px', cfg['normal_keypoint_px_std']]
    noise = _list(cfg['noise_cells_px'])
    if noise:
        cmd += ['--noise-px', ','.join(noise)]
    if cfg['normal_model'] == 'none' or not _is_true(context, 'use_measured_normal'):
        cmd.append('--no-measured-normals')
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
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sim'), 'launch', 'foxglove.launch.py')),
        condition=IfCondition(LaunchConfiguration('foxglove')))


def generate_launch_description():
    args = [
        DeclareLaunchArgument('cv_source', default_value='emulator',
                              choices=['emulator', 'images']),
        DeclareLaunchArgument('detector_stats', default_value='',
                              description="imitate this model's measured misses, misread "
                                          'numbers, corner error and false detections: a name '
                                          'in detectors/ or a path to score_v6.py --json output'),
        DeclareLaunchArgument('detector_confidence', default_value='0.35',
                              description='which threshold of detector_stats to use'),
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
        # Don't raise to 0.02: slow spinning cells fail.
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
        DeclareLaunchArgument('normal_model', default_value='node',
                              choices=['none', 'analytic', 'node'],
                              description="bench_world's plate normals (has_normal). none; "
                                          'analytic: a noisy normal, no flip check; node: '
                                          "roi_depth_node's solver and std"),
        DeclareLaunchArgument('normal_keypoint_px_std', default_value='1.0',
                              description='keypoint pixel noise added to the corners, and '
                                          "behind normal_model:=analytic's yaw std"),
        DeclareLaunchArgument('normal_assumed_px_std', default_value='',
                              description="roi_depth_node's normal_yaw_px_std: the noise its "
                                          'yaw std assumes, with normal_model:=node; empty: '
                                          "roi_depth_query's armor_geometry.yaml"),
        DeclareLaunchArgument('plate_bar_spacing_m', default_value='',
                              description="normals' keypoint rectangle width (m); empty: "
                                          "roi_depth_query's armor_geometry.yaml"),
        DeclareLaunchArgument('plate_bar_length_m', default_value='',
                              description="normals' keypoint rectangle height (m); empty: "
                                          "roi_depth_query's armor_geometry.yaml"),
        DeclareLaunchArgument('plate_real_bar_spacing_m', default_value='',
                              description="the panel's true keypoint rectangle width (m), "
                                          'when it differs from plate_bar_spacing_m'),
        DeclareLaunchArgument('plate_real_bar_length_m', default_value='',
                              description="the panel's true keypoint rectangle height (m), "
                                          'when it differs from plate_bar_length_m'),
        DeclareLaunchArgument('noise_cells_px', default_value='2 3',
                              description='extra still and 2 m/s cells at this keypoint noise '
                                          '(px), when the tracker uses normals, or none'),
        DeclareLaunchArgument('normal_yaw_std_floor_rad', default_value='0.03',
                              description="floor on normals' yaw std (rad), with a normal_model"),
        DeclareLaunchArgument('normal_flip_probability', default_value='0.0',
                              description="chance a normal is IPPE's mirrored solution, "
                                          'with normal_model:=analytic'),
        DeclareLaunchArgument('use_measured_normal', default_value='true',
                              choices=['true', 'false'],
                              description="target_tracker's use_measured_normal; false runs "
                                          "the robot's default, in -nonormals cells"),
        DeclareLaunchArgument('panel_layout', default_value='both',
                              choices=['flat', 'staggered', 'both']),
        DeclareLaunchArgument('skip_stationary', default_value='false'),
        DeclareLaunchArgument('only_stationary', default_value='false'),
        DeclareLaunchArgument('stationary_yaws', default_value='10 20 30',
                              description='extra still targets turned this far (deg), or none'),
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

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
Aiming bench: the MCB's aim planner against a perfectly known target, no gz.

`ros2 launch sim shot_hit.launch.py [speeds:='0.5 1'] [only_stationary:=true]`.
sim_clock publishes /clock, point_shooter puts root at POINT_SHOOTER
(bouncing along y at shooter_speed), target_driver moves the phantom target,
target_state_truth feeds the target manager, mcb_aim_standin runs the firmware's
AimPlanner on the managed state, and the C++ harness sends each shot toward the newest
aim (a perfect gimbal). Every miss is the planner's. The separate tracking bench scores
target estimation.
Stops when the tests finish; Ctrl-C stops the whole stack. `run_tests:=false`
brings up the stack alone (the C++ harness does that).
"""
import json
import os
import subprocess
from types import SimpleNamespace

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
from sim.suite_exit import finish_suite, suite_command


def _is_true(context, name):
    return context.launch_configurations[name].lower() in ('true', '1', 'yes')


def _require_aim_standin():
    # Built from the firmware checkout's AimPlanner; absent without it.
    exe = os.path.join(get_package_prefix('sim'), 'lib', 'sim', 'mcb_aim_standin')
    if not os.path.exists(exe):
        raise RuntimeError('mcb_aim_standin is missing: build sim with firmware/MCBV3 '
                           'checked out (README "MCB aim stand-in")')


def _stack(context):
    _require_aim_standin()
    constants = subprocess.run(
        ['ros2', 'run', 'sim', 'shot_hit_suite', '--print-launch-constants'],
        check=True, capture_output=True, text=True).stdout
    harness = SimpleNamespace(**json.loads(constants))

    headless = _is_true(context, 'headless') or display_error() is not None
    actions = _point_stack(context, harness, headless)
    if not _is_true(context, 'run_tests'):
        return actions
    return actions + _tests(context)


def cv_node(executable, package='thornbots_pkg', **params):
    return Node(package=package, executable=executable, name=executable,
                output='screen', parameters=[{'use_sim_time': True, **params}])


def _aim_node(context, harness):
    cfg = context.launch_configurations
    # The bench models a perfect gimbal; spin mode defaults to firmware tuning.
    params = {'tick_topic': '/cv/target/tick', 'state_ack_topic': '/cv/target/state_ack',
              'shooter_z': harness.POINT_SHOOTER[2], 'spin_mode': cfg['spin_mode'],
              'publish_pacing_ready': float(cfg['real_time_factor']) <= 0}
    if _is_true(context, 'run_tests') or _is_true(context, 'arm_per_case'):
        params['fire_window_ms'] = [0, 0]
    if cfg['spin_mode'] != 'chase' and (cfg['chase_settle_s'] or cfg['chase_margin_s']):
        raise ValueError('chase window overrides require spin_mode:=chase')
    if cfg['spin_mode'] == 'chase':
        for name in ('chase_settle_s', 'chase_margin_s'):
            if cfg[name]:
                params[name] = float(cfg[name])
    if cfg['panel_switch_margin_rad']:
        params['panel_switch_margin_rad'] = float(cfg['panel_switch_margin_rad'])
    return cv_node('mcb_aim_standin', package='sim', **params)


def _point_stack(context, harness, headless):
    # No world, no robot: a /clock, our chassis as odom->root and /dji_serial_bridge/pose,
    # the phantom target and its true state, and the aim planner. A perfect
    # gimbal: it holds each 40 Hz aim until the next, with no lag after.
    rate = max(0.0, float(context.launch_configurations['real_time_factor']))
    # rate 0: as fast as every stage below keeps up, each output's stamp
    # within one of its periods of sim time (truth and our pose at 60 Hz,
    # the aim and the scorer paced at TEST_PROGRESS_HZ).
    aim_period = 1.0 / harness.TEST_PROGRESS_HZ
    pace = ['/cv/manager/input_ack std_msgs/msg/Header 0.020',
            '/dji_serial_bridge/pose dji_serial_bridge/msg/RobotPose 0.020',
            f'/cv/target/tick std_msgs/msg/Header {aim_period}',
            # The scorer isn't spun between cells, so the clock holds there. One
            # parameter call may wait 20 s before it fails the cell.
            f'/bench/progress std_msgs/msg/Header {aim_period} 30']
    ready_topics = ['/mcb_aim_standin/pacing_ready']
    if _is_true(context, 'run_tests') or _is_true(context, 'arm_per_case'):
        ready_topics.append('/bench/ready')
    x, y, z = harness.POINT_SHOOTER
    actions = [
        Node(package='sim', executable='sim_clock', name='sim_clock', output='screen',
             parameters=[{'rate': rate, 'pace_topics': pace,
                          'pacing_ready_topics': ready_topics}]),
        # Our chassis: a second target_driver, no spin, bouncing along y
        # through root at shooter_speed (0 holds it at POINT_SHOOTER).
        Node(package='sim', executable='target_driver', name='shooter_driver', output='screen',
             remappings=[('/target/ground_truth_odom', '/shooter/ground_truth_odom')],
             parameters=[{'use_sim_time': True, 'spin_hz': 0.0, 'center_x': x,
                          'center_y': y, 'target_z': z, 'path_angle_deg': 0.0,
                          'half_width': harness.SHOOTER_HALF_WIDTH,
                          'target_speed': float(context.launch_configurations['shooter_speed'])}]),
        cv_node('point_shooter', package='sim'),
        cv_node('target_driver', package='sim', target_speed=0.0, spin_hz=0.0,
                yaw_offset=(float(context.launch_configurations['target_yaw_deg']) *
                            3.141592653589793 / 180.0)),
        cv_node('target_state_truth', package='sim',
                output_topic='/cv/tracker/target_state',
                model_yaw_jitter_rad=float(context.launch_configurations['model_yaw_jitter_rad'])),
        cv_node('target_manager', state_ack_topic='/cv/manager/input_ack',
                consumer_ack_topic='/cv/target/state_ack'),
        _aim_node(context, harness),
    ]
    if not headless:
        actions.append(cv_node('target_state_markers', package='sim'))
        actions.append(Node(
            package='sim', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', os.path.join(get_package_share_directory('sim'), 'rviz',
                                          'cv_target.rviz')],
            parameters=[{'use_sim_time': True}]))
    return actions


def _tests(context):
    cmd = [*suite_command('shot_hit_suite'), '--external-stack',
           '--panel-layout', context.launch_configurations['panel_layout'],
           '--target-path', context.launch_configurations['target_path'],
           '--shooter-speed', context.launch_configurations['shooter_speed'],
           '--spin-mode', context.launch_configurations['spin_mode']]
    speeds = context.launch_configurations['speeds'].replace(',', ' ').split()
    if speeds:
        cmd += ['--shot-speeds', ','.join(speeds)]
    for arg, opt in (('panel_switch_margin_rad', '--panel-switch-margin-rad'),
                     ('target_yaw_deg', '--shot-yaw-deg'),
                     ('target_spin_hz', '--shot-spin'),
                     ('model_yaw_jitter_rad', '--model-yaw-jitter-rad')):
        if context.launch_configurations[arg] and not (
                arg == 'target_yaw_deg' and
                float(context.launch_configurations[arg]) == 0.0):
            cmd += [opt, context.launch_configurations[arg]]
    for arg, opt in (('duration', '--shot-duration'), ('log_dir', '--log-dir')):
        if context.launch_configurations[arg]:
            cmd += [opt, context.launch_configurations[arg]]
    for arg in ('skip_stationary', 'only_stationary', 'headless'):
        if _is_true(context, arg):
            cmd.append('--' + arg.replace('_', '-'))
    cmd += context.launch_configurations['pytest_args'].split()

    tests = ExecuteProcess(cmd=cmd, name='shot_hit_tests', output='screen')
    done = RegisterEventHandler(OnProcessExit(
        target_action=tests,
        on_exit=lambda event, context: finish_suite(event, context, 'shot-hit')))
    return [tests, done]


def _foxglove():
    # launch/foxglove.launch.py; it stands down if the port is taken.
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sim'), 'launch', 'foxglove.launch.py')),
        condition=IfCondition(LaunchConfiguration('foxglove')))


def generate_launch_description():
    args = [
        DeclareLaunchArgument('run_tests', default_value='true',
                              description='false: bring up the stack only'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='skip rviz2'),
        DeclareLaunchArgument('real_time_factor', default_value='0',
                              description="sim_clock's rate, sim seconds per wall second; "
                                          '0 runs as fast as the stack keeps up'),
        DeclareLaunchArgument('speeds', default_value='',
                              description="target speeds (m/s), e.g. '0.5 1'; "
                                          'empty = the harness default sweep'),
        DeclareLaunchArgument('arm_per_case', default_value='false',
                              description='Start disarmed for an external scorer'),
        DeclareLaunchArgument('duration', default_value='',
                              description='sim-time seconds scored per case'),
        DeclareLaunchArgument('target_path', default_value='lateral',
                              choices=['lateral', 'radial', 'diagonal'],
                              description='across the view, down the camera ray, or both'),
        DeclareLaunchArgument('shooter_speed', default_value='0.0',
                              description='our own chassis speed (m/s), bouncing along y '
                                          'through every case; 0 holds it still'),
        DeclareLaunchArgument('spin_mode', default_value='firmware',
                              choices=['firmware', 'chase', 'shotgating'],
                              description='spin policy; firmware uses its constants'),
        DeclareLaunchArgument('chase_settle_s', default_value='',
                              description='chase override; empty uses firmware tuning'),
        DeclareLaunchArgument('chase_margin_s', default_value='',
                              description='chase override; empty uses firmware tuning'),
        DeclareLaunchArgument('panel_switch_margin_rad', default_value='',
                              description='optional panel switch margin; empty keeps '
                                          "the firmware's"),
        DeclareLaunchArgument('target_yaw_deg', default_value='0',
                              description='target initial yaw in degrees'),
        DeclareLaunchArgument('target_spin_hz', default_value='',
                              description='override target spin for shot_hit cells'),
        DeclareLaunchArgument('model_yaw_jitter_rad', default_value='0',
                              description='synthetic 4 Hz target-state yaw jitter amplitude'),
        DeclareLaunchArgument('panel_layout', default_value='both',
                              choices=['flat', 'staggered', 'both']),
        DeclareLaunchArgument('skip_stationary', default_value='false'),
        DeclareLaunchArgument('only_stationary', default_value='false'),
        DeclareLaunchArgument('log_dir', default_value='',
                              description='where shots.jsonl and panel_hits.jsonl go; '
                                          'empty = the harness default'),
        DeclareLaunchArgument('foxglove', default_value=FOXGLOVE_DEFAULT,
                              description='Foxglove bridge on :8765'),
        DeclareLaunchArgument('pytest_args', default_value='',
                              description="extra gtest args, e.g. '--gtest_filter=*flat*'"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_stack), _foxglove()])

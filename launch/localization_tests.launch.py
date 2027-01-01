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
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sim.dds_switch import FOXGLOVE_DEFAULT, udp_env
from sim.display import display_error
from sim.field import BLUE_START, LOOP_CENTRE, team_start_args
from sim.suite_exit import finish_suite

SIM_PASSTHROUGH = ('odom_noise_enabled', 'odom_drift_stddev', 'odom_jitter_stddev',
                   'odom_jerk_stddev', 'odom_jerk_bias_enabled', 'odom_jerk_bias_x',
                   'odom_jerk_bias_y', 'odom_slip_ratio')
# Keeps localization's early "waiting for transform" noise out of the scanned logs.
LOCALIZATION_DELAY_S = 8.0
# Uncapped, jerk_with_motion's error doubles on a fast host.
DRIFT_REAL_TIME_FACTOR = '2'


def _spawn(backend):
    return BLUE_START if backend == 'amcl' else LOOP_CENTRE


def _is_true(context, name):
    return context.launch_configurations[name].lower() in ('true', '1', 'yes')


def _real_time_factor(config):
    default = DRIFT_REAL_TIME_FACTOR if config['suite'] == 'drift' else '0'
    return config['real_time_factor'] or default


def _stack(context):
    config = context.launch_configurations
    part = config['part']
    windows = not _is_true(context, 'headless') and display_error() is None
    gui = 'true' if windows else 'false'
    pkg_share = get_package_share_directory('sim')
    rviz_dir = os.path.join(pkg_share, 'rviz')
    backend = config['backend']
    sim_args = {'gui': gui, 'rviz': gui, 'foxglove': 'false',
                'real_time_factor': _real_time_factor(config),
                'rviz_config': os.path.join(rviz_dir, 'recording', 'localization.rviz'),
                'gz_gui_config': os.path.join(rviz_dir, 'localization-gz.config')}
    sim_args['x'], sim_args['y'] = (str(v) for v in _spawn(backend))
    sim_args.update({k: config[k] for k in SIM_PASSTHROUGH if k in config})
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        launch_arguments=sim_args.items())

    robot_args = {**team_start_args(),
                  'real_hardware': 'false', 'localization_mode': backend,
                  'use_rf2o': config['use_rf2o'],
                  'load_map': 'false' if backend == 'mapping' else 'true',
                  'enable_target_tracker': 'false', 'enable_target_selector': 'false',
                  'enable_cv_target_bridge': 'false'}
    if backend == 'none':
        robot_args.update(blue_start_x=str(LOOP_CENTRE[0]),
                          blue_start_y=str(LOOP_CENTRE[1]))
    if backend == 'slam':
        raise RuntimeError('backend:=slam needs a saved pose graph; none ships '
                           '(sentry_localization README.md map_file)')
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('thornbots_pkg'), 'launch', 'auto.launch.py')),
        launch_arguments=robot_args.items())
    if part == 'robot':
        return [robot]
    actions = [sim]
    if windows:
        map_file = (os.path.join(get_package_share_directory('sentry_localization'),
                                 'map', 'clean_map.yaml') if backend == 'none' else '')
        actions.append(Node(
            package='sim', executable='localization_view', output='screen',
            additional_env=udp_env(),
            parameters=[{'use_sim_time': True, 'backend': backend,
                         'reference_map': map_file}]))
    if part == 'all':
        actions.append(TimerAction(period=LOCALIZATION_DELAY_S, actions=[robot]))
    return actions


def _tests(context):
    config = context.launch_configurations
    suite = config['suite']
    cmd = [os.path.join(get_package_prefix('sim'), 'lib', 'sim', 'localization_suite'),
           '--suite', suite, '--real-time-factor', _real_time_factor(config)]
    if _is_true(context, 'headless'):
        cmd.append('--headless')
    if config['speed']:
        cmd += ['--speed', config['speed']]
    if config['drive_accel']:
        cmd += ['--drive-accel', config['drive_accel']]
    if config['spawn_yaw_deg']:
        cmd += ['--spawn-yaw-deg', config['spawn_yaw_deg']]
    if _is_true(context, 'restart_sim'):
        cmd.append('--restart-sim')
    if suite == 'ekf':
        cmd.append('--run-on-demand')
    if suite == 'drift':
        cmd += ['--backend', config['backend'],
                '--use-rf2o' if _is_true(context, 'use_rf2o') else '--no-use-rf2o']
        spawn = _spawn(config['backend'])
        cmd += ['--spawn-x', str(spawn[0]), '--spawn-y', str(spawn[1])]
        if config['scenario']:
            cmd += ['--scenario', config['scenario']]
    else:
        for arg in ('ekf_slip_ratio', 'ekf_drift_stddev', 'ekf_seconds'):
            if config[arg]:
                cmd += ['--' + arg.replace('_', '-'), config[arg]]
    cmd += config['gtest_args'].split()
    cmd += config['pytest_args'].split()

    # UDP only: REF_SYS must not depend on reused Fast DDS SHM channels across stack restarts.
    tests = ExecuteProcess(cmd=cmd, name='localization_tests', output='screen',
                           additional_env=udp_env(),
                           sigterm_timeout='30')
    done = RegisterEventHandler(OnProcessExit(
        target_action=tests,
        on_exit=lambda event, context: finish_suite(event, context, 'localization')))
    return [tests, done]


def _launch(context):
    return _tests(context) if _is_true(context, 'run_tests') else _stack(context)


def _foxglove():
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sim'), 'launch', 'foxglove.launch.py')),
        condition=IfCondition(LaunchConfiguration('foxglove')))


def generate_launch_description():
    args = [
        DeclareLaunchArgument('run_tests', default_value='true',
                              description='false: bring up one scenario stack only'),
        DeclareLaunchArgument('suite', default_value='drift', choices=['drift', 'ekf']),
        DeclareLaunchArgument('part', default_value='all', choices=['all', 'sim', 'robot'],
                              description='run_tests:=false only: sim, robot stack, or both'),
        DeclareLaunchArgument('restart_sim', default_value='false',
                              description='fresh sim per scenario instead of one per run'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='skip the gz GUI and rviz2'),
        DeclareLaunchArgument('real_time_factor', default_value='',
                              description='sim speed cap; 0 = as fast as it runs, '
                                          'empty = 2 for drift, 0 for ekf'),
        DeclareLaunchArgument('backend', default_value='amcl',
                              choices=['slam', 'mapping', 'amcl', 'none'],
                              description='who owns map->nav_odom (drift suite)'),
        DeclareLaunchArgument('use_rf2o', default_value='true',
                              description='fuse rf2o into nav_odom->root navigation '
                                          'pose (drift suite)'),
        DeclareLaunchArgument('scenario', default_value='',
                              description='one drift scenario; empty = all'),
        DeclareLaunchArgument('speed', default_value='',
                              description='cornering-loop m/s; empty = 4.0'),
        DeclareLaunchArgument('drive_accel', default_value='',
                              description='m/s^2 ramp on every drift leg; empty = 20, 0 = step'),
        DeclareLaunchArgument('spawn_yaw_deg', default_value='',
                              description='drift reset heading off spawn, deg; empty = 0'),
        DeclareLaunchArgument('ekf_slip_ratio', default_value='',
                              description='ekf suite; empty = the suite default'),
        DeclareLaunchArgument('ekf_drift_stddev', default_value='',
                              description='ekf suite; empty = the suite default'),
        DeclareLaunchArgument('ekf_seconds', default_value='',
                              description='ekf suite; empty = the suite default'),
        DeclareLaunchArgument('foxglove', default_value=FOXGLOVE_DEFAULT,
                              description='Foxglove bridge on :8765'),
        DeclareLaunchArgument('gtest_args', default_value='',
                              description='extra GoogleTest arguments'),
        DeclareLaunchArgument('pytest_args', default_value='',
                              description='deprecated alias for gtest_args'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_launch), _foxglove()])

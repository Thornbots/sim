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

"""Gazebo hardware fixture, compiled sentry firmware, and the real UART bridge."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from sim.display import display_error
from sim.field import BLUE_START, team_start_args
from sim.mcb_link import default_mcb_link


def stack(context):
    windows = display_error() is None
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sim'), 'launch', 'sim.launch.py')),
        launch_arguments={'pose_emulator': 'false', 'camera': 'false',
                          'gui': str(windows).lower(), 'rviz': str(windows).lower(),
                          'mcb_physics': 'true', 'mcb_drive': LaunchConfiguration('drive'),
                          'mcb_device_link': LaunchConfiguration('device_link'),
                          'mcb_auto_fire': LaunchConfiguration('auto_fire'),
                          'firmware_binary': LaunchConfiguration('firmware_binary'),
                          'mcb_backend': LaunchConfiguration('backend'),
                          'x': str(BLUE_START[0]), 'y': str(BLUE_START[1]),
                          'real_time_factor': '1'}.items())
    bridge = Node(package='dji_serial_bridge', executable='dji_serial_bridge_node',
                  name='dji_serial_bridge', output='screen', parameters=[{
                      'use_sim_time': True, 'device': LaunchConfiguration('device_link'),
                      'debug_log': False}])
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('thornbots_pkg'), 'launch', 'auto.launch.py')),
        launch_arguments={**team_start_args(),
                          'real_hardware': 'false', 'localization_mode': 'none',
                          'use_rf2o': 'false', 'idle_direction': 'hold',
                          'camera_latency_s': LaunchConfiguration('camera_latency_s')}.items())
    relay = Node(package='thornbots_pkg', executable='mcb_relay', output='screen',
                 parameters=[{'use_sim_time': True, 'absolute_pose': False,
                              'localization_odom_topic': '/localization/odom',
                              'navigation_frame': 'nav_odom'}])
    # NAV_GOALs for drive:=simple/auto; auto.launch.py starts it only on real hardware.
    waypoint_nav = Node(package='thornbots_nav', executable='waypoint_nav', output='screen',
                        parameters=[os.path.join(get_package_share_directory('thornbots_nav'),
                                                 'config', 'route.yaml'),
                                    {'use_sim_time': True, 'goal_frame': 'nav_odom'}])
    ready = Node(package='sim', executable='mcb_ready', output='screen',
                 arguments=[LaunchConfiguration('device_link'), PythonExpression([
                     "'600' if '", LaunchConfiguration('backend'), "' == 'renode' else '30'"])])
    start_uart = RegisterEventHandler(OnProcessExit(
        target_action=ready,
        on_exit=lambda event, context: [
            bridge, relay, waypoint_nav] if event.returncode == 0 else [
            EmitEvent(event=Shutdown(reason='MCB UART readiness failed'))]))
    return [sim, start_uart, ready,
            TimerAction(period=8.0, actions=[robot])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('firmware_binary', default_value='',
                              description='MCB executable or board ELF; default is the '
                                          'selected backend release build'),
        DeclareLaunchArgument('backend', default_value='renode', choices=['hosted', 'renode']),
        DeclareLaunchArgument('device_link', default_value=default_mcb_link()),
        DeclareLaunchArgument('drive', default_value='stop', choices=['stop', 'simple', 'auto']),
        DeclareLaunchArgument('auto_fire', default_value='true'),
        DeclareLaunchArgument('cv_camera_latency_s', default_value='0.0',
                              description='With spawn_target:=true: how late detections are '
                                          'stamped, seconds'),
        DeclareLaunchArgument('camera_latency_s',
                              default_value=LaunchConfiguration('cv_camera_latency_s'),
                              description="target_tracker's correction for that lateness; "
                                          'set it apart to leave an error in'),
        OpaqueFunction(function=stack),
    ])

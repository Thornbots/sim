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
Launches gz sim with the default field world (world/model.config) and spawns the sentry robot.

The robot is urdf/<model>.urdf.xacro.

Usage: `ros2 launch sim sim.launch.py [gui:=false] [rviz:=false] [foxglove:=false]
[world:=/abs/path.sdf] [model:=sentry] [real_time_factor:=0] [odom_noise_enabled:=true]`.
model defaults to sentry_v2. To fire a one-time odom "jerk" (odom_jerk_stddev:= sets its
size in meters), once sim is up:
`ros2 service call /pose_emulator/trigger_jerk std_srvs/srv/Trigger`.
"""
import os
import re
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitution import Substitution
from launch.substitutions import (
    Command, LaunchConfiguration, PythonExpression)
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from sim.auto_explore import SPAWN_YAW
from sim.clock_bridge import clock_bridge_node
from sim.dds_switch import (
    dds_environment, FOXGLOVE_DEFAULT, remote_dds_argument, udp_env)
from sim.display import display_error
from sim.field import blue_start, default_world, world_path
from sim.gz_process import gz_server_process, gz_sim_process
from sim.mcb_link import default_mcb_link
from sim.suite_exit import finish_suite


def _is_true(context, name):
    return context.launch_configurations[name].lower() in ('true', '1', 'yes')


RTF_TAG = re.compile(r'<real_time_factor>[^<]*</real_time_factor>')


def _gz_gui(context):
    config = context.launch_configurations['gz_gui_config']
    return [gz_sim_process(['-g', *(['--gui-config', config] if config else [])],
                           name='gazebo_gui')]


def _world_with_rtf(context):
    """Copy the world with the requested speed cap and optional MCB lockstep gate."""
    rtf = context.launch_configurations['real_time_factor']
    lockstep = context.launch_configurations['lockstep'].lower() in ('true', '1', 'yes')
    if not rtf and not lockstep:
        return []
    world = context.launch_configurations['world']
    with open(world) as f:
        sdf = f.read()
    if rtf:
        rtf = str(float(rtf))  # reject a typo before gz sees it
        if not RTF_TAG.search(sdf):
            raise RuntimeError('real_time_factor:= needs a <real_time_factor> tag in the world')
        sdf = RTF_TAG.sub(f'<real_time_factor>{rtf}</real_time_factor>', sdf)
    if lockstep:
        epoch_zero = context.launch_configurations['uart_epoch_zero'].lower() in (
            'true', '1', 'yes')
        startup = ('<strict_startup>true</strict_startup>'
                   '<epoch_zero_startup>true</epoch_zero_startup>'
                   '<epoch_zero_scan_topic>/scan</epoch_zero_scan_topic>' if epoch_zero else '')
        max_wait = context.launch_configurations['startup_wait_s'] if epoch_zero else '5.0'
        sdf = sdf.replace('</world>',
                          '<plugin filename="lockstep_gate" name="sim::LockstepGate">'
                          f'<max_wait_s>{max_wait}</max_wait_s>{startup}</plugin></world>', 1)
    with tempfile.NamedTemporaryFile(mode='w', prefix='sim_world_', suffix='.sdf',
                                     delete=False) as f:
        path = f.name
        f.write(sdf)

    def remove_world(event, context):
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass  # Shutdown can be emitted by both the parent and child launch.
        return []

    return [SetLaunchConfiguration('world', path),
            RegisterEventHandler(OnShutdown(on_shutdown=remove_world))]


class _WorldStart(Substitution):
    """Blue's start on the selected world, for the x (0) or y (1) default."""

    def __init__(self, axis):
        super().__init__()
        self._axis = axis

    def describe(self):
        return f"the world's blue start {'xy'[self._axis]}"

    def perform(self, context):
        return str(blue_start(context.launch_configurations['world'])[self._axis])


def generate_launch_description():
    pkg_share = get_package_share_directory('sim')

    default_rviz_config = os.path.join(pkg_share, 'rviz', 'config.rviz')

    world_arg = DeclareLaunchArgument(
        'world', default_value=default_world(pkg_share),
        description='Full path to the .sdf world file to load; its <world> must be named field'
    )
    lockstep_arg = DeclareLaunchArgument(
        'lockstep', default_value='false',
        description='load the MCB lockstep gate; e2e.launch.py supplies its coordinator')
    model_arg = DeclareLaunchArgument(
        'model', default_value='sentry_v2', choices=['sentry_v2', 'sentry'],
        description='gz robot model: sentry_v2 (the new CAD, driven with contact) '
                    'or sentry (the old collision-free ghost)'
    )
    model_xacro = [os.path.join(pkg_share, 'urdf', ''), LaunchConfiguration('model'),
                   '.urdf.xacro']
    robot_name_arg = DeclareLaunchArgument(
        'robot_name', default_value='sentry',
        description='Name the robot is spawned with in the sim'
    )
    team_arg = DeclareLaunchArgument(
        'team', default_value='', choices=['', 'red', 'blue'],
        description='sentry_v2 team look (README.md#team-look); empty keeps the plain colours')
    x_arg = DeclareLaunchArgument('x', default_value=_WorldStart(0))
    y_arg = DeclareLaunchArgument('y', default_value=_WorldStart(1))
    z_arg = DeclareLaunchArgument('z', default_value='0.03')
    yaw_arg = DeclareLaunchArgument(
        'yaw', default_value=str(SPAWN_YAW),
        description='Spawn heading, rad CCW; both teams boot facing +y')
    # Windows default off where no display opens; watch in Foxglove there.
    windows = 'true' if display_error() is None else 'false'
    gz_gui_config_arg = DeclareLaunchArgument(
        'gz_gui_config', default_value='', description='Optional gz GUI configuration path')
    gui_arg = DeclareLaunchArgument(
        'gui', default_value=windows,
        description='Set to false to run gz sim headless (server only)'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value=windows,
        description='Set to false to skip launching rviz2'
    )
    foxglove_arg = DeclareLaunchArgument(
        'foxglove', default_value=FOXGLOVE_DEFAULT,
        description='Foxglove bridge on :8765 (launch/foxglove.launch.py); '
        'default $THORNBOTS_FOXGLOVE or false'
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config', default_value=default_rviz_config,
        description='Full path to the rviz2 config file to load'
    )
    camera_arg = DeclareLaunchArgument(
        'camera', default_value='false',
        description='Set to true to add the depth camera to the robot and publish '
                    "it as the D435's /depth and /color topics; off by default "
                    'because rendering it costs sim speed'
    )
    camera_on = IfCondition(LaunchConfiguration('camera'))
    real_time_factor_arg = DeclareLaunchArgument(
        'real_time_factor', default_value='',
        description="Override the world's <real_time_factor>; 0 runs as fast as "
                    "the machine can, empty keeps the world file's value"
    )

    # --- Optional synthetic wheel-odometry drift injection (pose emulator).
    # Off by default: /dji_serial_bridge/pose reports exact displacement from boot. Turn
    # it on to exercise/demonstrate slam_toolbox's map->nav_odom correction, which
    # otherwise has nothing real to correct against in sim.
    odom_noise_enabled_arg = DeclareLaunchArgument(
        'odom_noise_enabled', default_value='false',
        description="Enable synthetic position drift/jitter on sim/pose_emulator's "
                    '/dji_serial_bridge/pose output'
    )
    odom_drift_stddev_arg = DeclareLaunchArgument(
        'odom_drift_stddev', default_value='0.0005',
        description='Stddev (m) of the per-callback random-walk step accumulated into drift'
    )
    odom_jitter_stddev_arg = DeclareLaunchArgument(
        'odom_jitter_stddev', default_value='0.001',
        description='Stddev (m) of independent, non-accumulating per-sample jitter'
    )
    # Sudden one-time position "jerk" (wheel slip / bumpy terrain / hitting
    # something), distinct from the smooth drift random-walk above. This is
    # event-triggered (call pose_emulator's ~/trigger_jerk service, see
    # module docstring) rather than fired automatically -- nothing here
    # decides when a jerk happens, that's left for a test harness (or a
    # real event source later) to decide.
    odom_jerk_stddev_arg = DeclareLaunchArgument(
        'odom_jerk_stddev', default_value='0.2',
        description='Stddev (m) of the one-time impulse applied when a jerk is triggered'
    )
    # Optional direction bias for the jerk above (see pose emulator's
    # declare_parameter comment) -- pulls the jerk toward
    # (odom_jerk_bias_x, odom_jerk_bias_y) instead of firing in a
    # uniformly random direction, for test loops whose corners sit close
    # to real walls. Off by default: existing random-direction jerk
    # behavior is unchanged unless explicitly enabled.
    odom_jerk_bias_enabled_arg = DeclareLaunchArgument(
        'odom_jerk_bias_enabled', default_value='false',
        description="Bias the jerk's direction toward (odom_jerk_bias_x, "
        'odom_jerk_bias_y) instead of a uniformly random direction'
    )
    odom_jerk_bias_x_arg = DeclareLaunchArgument(
        'odom_jerk_bias_x', default_value='0.0',
        description='X target (m) the jerk direction is biased toward, when enabled'
    )
    odom_jerk_bias_y_arg = DeclareLaunchArgument(
        'odom_jerk_bias_y', default_value='0.0',
        description='Y target (m) the jerk direction is biased toward, when enabled'
    )
    # Continuous wheel slip -- see pose emulator's declare_parameter
    # comment for the full model (a FRACTION of every meter driven lost
    # from reported odometry, not a fixed amount lost per unit time like
    # drift above). 0.0 default: reported motion exactly tracks true
    # motion, unchanged from before this arg existed.
    odom_slip_ratio_arg = DeclareLaunchArgument(
        'odom_slip_ratio', default_value='0.0',
        description='Fraction (0-1) of true distance traveled lost from '
        'reported odometry, e.g. 0.5 = wheels report only '
        'half the distance actually driven'
    )

    # --- Optional fast-moving-target CV simulation (target_driver +
    # CV target emulator node. Off by default -- no new nodes/topics run
    # unless spawn_target:=true is passed, and neither new node depends on
    # thornbots_pkg's SLAM/AMCL/EKF stack (auto.launch.py); both only need
    # /sim/raw_odom + /sim/raw_joint_states, produced inside sim itself.
    # See README.md's ## Notes for the noise model / FK / dwell-count
    # rationale.
    pose_emulator_arg = DeclareLaunchArgument(
        'pose_emulator', default_value='true',
        description='Publish /dji_serial_bridge/pose from gz truth; false when the MCB '
                    'emulator sends POSE_MSG'
    )
    spawn_target_arg = DeclareLaunchArgument(
        'spawn_target', default_value='false',
        description='Launch target_driver + cv_target_emulator for CV detection testing'
    )
    target_speed_arg = DeclareLaunchArgument(
        'target_speed', default_value='2.0',
        description="Target chassis lateral speed (m/s) for target_driver's traverse path"
    )
    target_spin_hz_arg = DeclareLaunchArgument(
        'target_spin_hz', default_value='1.5',
        description='Target chassis spin rate (Hz) -- the "wiggle" defense per '
                    'ARCC_2026_SENTRY_CONTEXT.md (typically 1-2 Hz)'
    )
    cv_noise_pos_stddev_arg = DeclareLaunchArgument(
        'cv_noise_pos_stddev', default_value='0.005',
        description='Stddev (m) of Gaussian position noise injected into '
                    "cv_target_emulator's panel_detections"
    )
    cv_panel_stagger_m_arg = DeclareLaunchArgument(
        'cv_panel_stagger_m', default_value='0.0',
        description='Height difference (m) between neighbouring target panels; '
                    'front/back sit half above centre, left/right half below'
    )
    cv_dropout_probability_arg = DeclareLaunchArgument(
        'cv_dropout_probability', default_value='0.03',
        description='Per-sample probability (0-1) cv_target_emulator drops an '
                    'otherwise-valid detection'
    )
    cv_publish_latency_s_arg = DeclareLaunchArgument(
        'cv_publish_latency_s', default_value='0.06',
        description='Fixed publish latency (s) cv_target_emulator adds before '
        'publishing a detection -- '
        "0.06 is a placeholder pending a real measurement (see point_to_cv_target's "
        'LatencyStat / plan verification item 9), not a measured number.'
    )
    cv_camera_latency_s_arg = DeclareLaunchArgument(
        'cv_camera_latency_s', default_value='0.0',
        description='How much later than its sample cv_target_emulator stamps a '
        "detection: camera latency for target_tracker's camera_latency_s to undo. "
        'mcb.launch.py sets both; give a separate auto.launch.py '
        'camera_latency_s:=<same value>'
    )
    robot_name = LaunchConfiguration('robot_name')

    # --- Resource path so gz sim can resolve model://sim/... URIs used
    # in the world file (they point at the meshes shipped under share/sim/world).
    # The parent of the package share dir is what needs to be on the path, since
    # the URI itself already starts with the package name (sim/world/...).
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join([
            os.path.dirname(pkg_share),
            pkg_share,
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ])
    )
    # --- gz-transport resolves the hostname unless GZ_IP is set, which cost
    # 20 s per process on a host with slow DNS. Everything here is local.
    gz_ip = SetEnvironmentVariable(name='GZ_IP', value=os.environ.get('GZ_IP', '127.0.0.1'))
    # --- gz finds sim's own systems (opponent_mover) in its lib dir.
    gz_plugin_path = SetEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value=os.pathsep.join([
            os.path.join(get_package_prefix('sim'), 'lib'),
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
        ])
    )
    # --- The GUI finds sim's FollowCamera plugin (recordings) in lib/sim/gui.
    gz_gui_plugin_path = SetEnvironmentVariable(
        name='GZ_GUI_PLUGIN_PATH',
        value=os.pathsep.join([
            os.path.join(get_package_prefix('sim'), 'lib', 'sim', 'gui'),
            os.environ.get('GZ_GUI_PLUGIN_PATH', ''),
        ])
    )
    # --- Start the gz sim server with the requested world. The GUI comes up
    # separately once the robot is in (gz_gui below): a GUI started with the
    # server takes its first state before the spawn and never shows the robot.
    # No shell between launch and gz: see sim/gz_process.py.
    gz_sim = OpaqueFunction(function=lambda context: [gz_server_process(
        LaunchConfiguration('world').perform(context),
        run=not _is_true(context, 'uart_epoch_zero'))])

    # --- Bridge sim clock to ROS so use_sim_time works everywhere.
    clock_bridge = clock_bridge_node(
        condition=UnlessCondition(LaunchConfiguration('uart_deterministic')))
    uart_clock_bridge = clock_bridge_node(
        '/sim/uart_clock', condition=IfCondition(LaunchConfiguration('uart_deterministic')))

    # --- Spawn the robot into the running world.
    # NOTE: deliberately -string (raw URDF text), NOT -topic
    # robot_description -- ros_gz_sim create's -topic subscription
    # reliably fails to receive robot_state_publisher's TRANSIENT_LOCAL
    # message (confirmed bug, not a startup race). See README.md.
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_sentry',
        output='screen',
        arguments=[
            '-string', Command(['xacro '] + model_xacro
                               + [' camera:=', LaunchConfiguration('camera'),
                                  ' mcb_physics:=', LaunchConfiguration('mcb_physics'),
                                  ' mcb_drive:=', LaunchConfiguration('mcb_drive'),
                                  ' firmware_binary:=', LaunchConfiguration('firmware_binary'),
                                  ' mcb_backend:=', LaunchConfiguration('mcb_backend'),
                                  ' mcb_game_stage:=', LaunchConfiguration('mcb_game_stage'),
                                  ' mcb_robot_id:=', LaunchConfiguration('mcb_robot_id'),
                                  ' mcb_device_link:=', LaunchConfiguration('mcb_device_link'),
                                  ' uart_relay_fixture:=',
                                  LaunchConfiguration('uart_relay_fixture'),
                                  ' uart_deterministic:=',
                                  LaunchConfiguration('uart_deterministic'),
                                  ' uart_epoch_zero:=', LaunchConfiguration('uart_epoch_zero'),
                                  ' uart_epoch_zero_ack:=',
                                  LaunchConfiguration('uart_epoch_zero_ack'),
                                  ' lidar_noise:=', PythonExpression([
                                      "'false' if '", LaunchConfiguration('lidar_keyed_noise'),
                                      "' == 'true' else 'true'"]),
                                  ' uart_pose_consumed:=',
                                  LaunchConfiguration('uart_pose_consumed'),
                                  ' uart_baud:=', LaunchConfiguration('uart_baud'),
                                  ' mcb_read_delay_ms:=', LaunchConfiguration('mcb_read_delay_ms'),
                                  ' mcb_auto_fire:=', LaunchConfiguration('mcb_auto_fire'),
                                  ' team:=', LaunchConfiguration('team'),
                                  ' name:=', robot_name]),
            '-name', robot_name,
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
            '-allow_renaming', PythonExpression([
                "'false' if '",
                LaunchConfiguration('uart_epoch_zero'),
                "'.lower() in ('true', '1', 'yes') else 'true'"]),
        ],
    )
    # Keep a short delay before spawning so gz sim's entity-creation service
    # has time to come up first. Triggered off clock_bridge's start (rather
    # than robot_state_publisher, which sim no longer runs -- thornbots_pkg owns
    # robot_state_publisher/TF now, see auto.launch.py) since clock_bridge
    # always starts regardless of the gui:= setting.
    delayed_spawn_robot = RegisterEventHandler(
        OnProcessStart(
            target_action=clock_bridge,
            on_start=[TimerAction(period=2.0, actions=[spawn_robot])],
        ), condition=UnlessCondition(LaunchConfiguration('uart_epoch_zero'))
    )
    delayed_uart_spawn_robot = RegisterEventHandler(
        OnProcessStart(
            target_action=uart_clock_bridge,
            on_start=[TimerAction(period=2.0, actions=[spawn_robot])],
        ), condition=UnlessCondition(LaunchConfiguration('uart_epoch_zero'))
    )
    robot_spawn_ready = Node(
        package='sim', executable='robot_spawn_ready', name='robot_spawn_ready', output='screen',
        condition=IfCondition(LaunchConfiguration('verify_epoch_zero_spawn')),
        parameters=[{'model': robot_name,
                     'startup_timeout_s': ParameterValue(
                         LaunchConfiguration('startup_wait_s'), value_type=float),
                     'x': ParameterValue(LaunchConfiguration('x'), value_type=float),
                     'y': ParameterValue(LaunchConfiguration('y'), value_type=float),
                     'z': ParameterValue(LaunchConfiguration('z'), value_type=float),
                     'yaw': ParameterValue(LaunchConfiguration('yaw'), value_type=float)}])
    spawn_failure = RegisterEventHandler(OnProcessExit(
        target_action=robot_spawn_ready,
        on_exit=lambda event, context: finish_suite(event, context, 'robot spawn verification')
        if event.returncode else []))
    create_failure = RegisterEventHandler(OnProcessExit(
        target_action=spawn_robot,
        on_exit=lambda event, context: finish_suite(event, context, 'robot creation')
        if event.returncode and context.launch_configurations['uart_epoch_zero'].lower() in
        ('true', '1', 'yes') else []))
    gz_gui = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[OpaqueFunction(function=_gz_gui)],
        ),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    # --- Bridge the gpu_lidar sensor's /scan topic (defined in the model xacro)
    # into ROS 2. The sim adapter adds acquisition timing and normalizes
    # invalid ranges before the shared hardware/sim lidar_self_filter.
    scan_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='scan_bridge',
        output='screen',
        arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
        remappings=[('/scan', '/sim/scan')],
        parameters=[{'use_sim_time': False}],
    )

    lidar_scan = Node(
        package='sim',
        executable='lidar_scan',
        output='screen',
        parameters=[{'use_sim_time': True, 'noise_stddev_m': ParameterValue(
            PythonExpression(["0.01 if '", LaunchConfiguration('lidar_keyed_noise'),
                              "' == 'true' else 0.0"]), value_type=float)}],
    )

    # --- Bridge the JointStatePublisher gazebo plugin's output into ROS 2, as
    # /sim/raw_joint_states -- ground-truth, sim-internal only. Real hardware
    # has no such topic (the Type-C board doesn't expose raw joint states),
    # so nothing outside sim should consume this directly; it only feeds
    # pose_emulator below, which repackages it into the same pose interface
    # real hardware speaks. That plugin (see the model xacro) only
    # publishes on the gz-transport topic
    # /world/<world>/model/<robot_name>/joint_state as gz.msgs.Model --
    # it does NOT talk to ROS on its own, hence this bridge.
    gz_joint_state_topic = [world_path('model/'), robot_name, '/joint_state']
    joint_state_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='joint_state_bridge',
        output='screen',
        arguments=[gz_joint_state_topic + ['@sensor_msgs/msg/JointState[gz.msgs.Model']],
        remappings=[(gz_joint_state_topic, '/sim/raw_joint_states')],
        parameters=[{'use_sim_time': False}],
    )

    # --- Bridge the OdometryPublisher gazebo plugin's output into ROS 2, as
    # /sim/raw_odom -- ground-truth, sim-internal only, for the same reason
    # as /sim/raw_joint_states above: real hardware has no raw /odom topic
    # either, only its Type-C pose interface. That plugin (see
    # the model xacro) only publishes on the gz-transport topic
    # /model/<robot_name>/odometry as gz.msgs.Odometry, not to ROS.
    gz_odom_topic = ['/model/', robot_name, '/odometry']
    odom_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='odom_bridge',
        output='screen',
        arguments=[gz_odom_topic + ['@nav_msgs/msg/Odometry[gz.msgs.Odometry']],
        remappings=[(gz_odom_topic, '/sim/raw_odom')],
        parameters=[{'use_sim_time': False}],
    )

    # --- Repackage /sim/raw_odom + /sim/raw_joint_states into the same
    # dji_serial_bridge/msg/RobotPose interface real hardware's Type-C board
    # publishes on /dji_serial_bridge/pose. thornbots_pkg's pose_translator is the only thing
    # that consumes pose data downstream of this, for both sim and real
    # hardware, so sim's job is purely to speak the same wire format here --
    # that's the "brain" package, sim is not (see
    # thornbots_pkg/launch/auto.launch.py).
    pose_emulator = Node(
        package='sim',
        executable='pose_emulator',
        name='pose_emulator',
        output='screen',
        condition=IfCondition(LaunchConfiguration('pose_emulator')),
        parameters=[{
            'use_sim_time': True,
            'odom_noise_enabled': ParameterValue(
                LaunchConfiguration('odom_noise_enabled'), value_type=bool
            ),
            'odom_drift_stddev': ParameterValue(
                LaunchConfiguration('odom_drift_stddev'), value_type=float
            ),
            'odom_jitter_stddev': ParameterValue(
                LaunchConfiguration('odom_jitter_stddev'), value_type=float
            ),
            'odom_jerk_stddev': ParameterValue(
                LaunchConfiguration('odom_jerk_stddev'), value_type=float
            ),
            'odom_jerk_bias_enabled': ParameterValue(
                LaunchConfiguration('odom_jerk_bias_enabled'), value_type=bool
            ),
            'odom_jerk_bias_x': ParameterValue(
                LaunchConfiguration('odom_jerk_bias_x'), value_type=float
            ),
            'odom_jerk_bias_y': ParameterValue(
                LaunchConfiguration('odom_jerk_bias_y'), value_type=float
            ),
            'odom_slip_ratio': ParameterValue(
                LaunchConfiguration('odom_slip_ratio'), value_type=float
            ),
        }],
    )

    # --- Bridges gz sim GUI's slider panel (fixed gz-transport topic
    # naming, not GUI-configurable) into headlink/headpitch's actual
    # command topics -- see the head slider relay node and README.md.
    # Not a ROS node (no rclpy), so no use_sim_time param.
    head_slider_relay = Node(
        package='sim',
        executable='head_slider_relay',
        name='head_slider_relay',
        output='screen',
    )

    # --- Drive the chassis in sim manually via /cmd_vel (sim/wasd_teleop.py).
    # root is a genuinely free link again (see the model xacro), so a
    # single VelocityControl plugin on it takes a Twist directly -- no more
    # splitting into per-joint commands the way the old prismatic-joint-chain
    # design needed.
    gz_cmd_vel_topic = ['/model/', robot_name, '/cmd_vel']
    cmd_vel_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='cmd_vel_bridge',
        output='screen',
        arguments=[gz_cmd_vel_topic + ['@geometry_msgs/msg/Twist]gz.msgs.Twist']],
        remappings=[(gz_cmd_vel_topic, '/cmd_vel')],
        parameters=[{'use_sim_time': False}],
    )

    # --- Teleport the chassis in sim via auto_explore's grid sweep.
    # root has no parent joint any more (see the model xacro), so gz's
    # physics now honors a direct world-pose write on it; auto_explore
    # calls gz's own `/world/<world>/set_pose` service through `gz service`.
    # set_pose_bridge offers the same service to ROS as
    # ros_gz_interfaces/srv/SetEntityPose, so actor_driver can call it
    # every tick without starting a process per call.
    set_pose_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='set_pose_bridge',
        output='screen',
        arguments=[world_path('set_pose') + '@ros_gz_interfaces/srv/SetEntityPose'],
        parameters=[{'use_sim_time': False}],
    )

    # --- Bridge for the head pan (see the model xacro's
    # JointPositionController on headlink, reintroduced now that root's
    # inflated rotational inertia and auto_explore's before/after
    # joint resets make it safe again). Lets the gz sim GUI's "Joint
    # Position Controller" panel slider and /head_pan_cmd drive the
    # head turn.
    gz_headlink_topic = ['/model/', robot_name, '/joint/headlink/cmd_pos']
    head_pan_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='head_pan_bridge',
        output='screen',
        arguments=[gz_headlink_topic + ['@std_msgs/msg/Float64]gz.msgs.Double']],
        remappings=[(gz_headlink_topic, '/head_pan_cmd')],
        parameters=[{'use_sim_time': False}],
    )

    # --- Bridge for the head-mounted camera's pitch (see the model xacro's
    # JointPositionController on headpitch), same pattern as head_pan_bridge
    # above.
    gz_headpitch_topic = ['/model/', robot_name, '/joint/headpitch/cmd_pos']
    head_pitch_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='head_pitch_bridge',
        output='screen',
        arguments=[gz_headpitch_topic + ['@std_msgs/msg/Float64]gz.msgs.Double']],
        remappings=[(gz_headpitch_topic, '/head_pitch_cmd')],
        parameters=[{'use_sim_time': False}],
    )

    # --- Bridge the camera (the model xacro's: depth only on sentry_v2, RGB-D
    # on the old sentry, whose colour image alone uses camera_image_bridge)
    # into ROS 2, remapped to the same topic names
    # realsense-ros uses on real hardware (see
    # realsense-yolov8-nitros-bridge/launch/isaac_ros_yolov8_realsense.launch.py)
    # so CV nodes written against the physical camera run unmodified in sim.
    camera_image_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='camera_image_bridge',
        condition=camera_on,
        output='screen',
        arguments=['/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
        remappings=[('/camera/image', '/color/image_raw')],
        parameters=[{'use_sim_time': False}],
    )
    # Depth rides one component container, the gz bridge beside
    # depth_camera_emulator (32FC1 metres to the D435's 16UC1 millimetres on
    # /depth/image_rect_raw, plus the latched identity /extrinsics/depth_to_color),
    # the way the robot's camera shares one with roi_depth_node: a 640x480
    # frame is past Fast DDS's 512 KB shared-memory segment, and over UDP
    # most frames drop. A test loads roi_depth_node into camera_container.
    camera_container = ComposableNodeContainer(
        name='camera_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        condition=camera_on,
        output='screen',
        parameters=[{'use_sim_time': True}],
        composable_node_descriptions=[
            ComposableNode(
                package='ros_gz_bridge',
                plugin='ros_gz_bridge::RosGzBridge',
                name='camera_depth_bridge',
                parameters=[{
                    'use_sim_time': True,
                    'bridge_names': ['depth'],
                    'bridges': {'depth': {
                        'ros_topic_name': '/sim/depth_image',
                        'gz_topic_name': '/camera/depth_image',
                        'ros_type_name': 'sensor_msgs/msg/Image',
                        'gz_type_name': 'gz.msgs.Image',
                        'direction': 'GZ_TO_ROS',
                    }},
                }],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='sim',
                plugin='sim::DepthCameraEmulator',
                name='depth_camera_emulator',
                parameters=[{'use_sim_time': True}],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
    )
    # One set of intrinsics, reused for colour and depth: sim's camera is a
    # single lens, so the extrinsics between them are identity too.
    camera_color_info_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='camera_color_info_bridge',
        condition=camera_on,
        output='screen',
        arguments=['/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
        remappings=[('/camera/camera_info', '/color/camera_info')],
        parameters=[{'use_sim_time': False}],
    )
    camera_depth_info_bridge = Node(
        package='sim',
        executable='gz_bridge',
        name='camera_depth_info_bridge',
        condition=camera_on,
        output='screen',
        arguments=['/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
        remappings=[('/camera/camera_info', '/depth/camera_info')],
        parameters=[{'use_sim_time': False}],
    )

    # --- Fast-moving-target CV simulation, gated behind spawn_target
    # (default false, see arg declarations above). Pure-ROS nodes -- no gz
    # entity/bridge involved, target_driver publishes ground truth directly
    # and cv_target_emulator computes the noisy detection from it, so both
    # can run standalone against bare sim.launch.py.
    target_driver = Node(
        package='sim',
        executable='target_driver',
        name='target_driver',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'target_speed': ParameterValue(
                LaunchConfiguration('target_speed'), value_type=float
            ),
            'spin_hz': ParameterValue(
                LaunchConfiguration('target_spin_hz'), value_type=float
            ),
            # The path stays in front of the robot whichever way it spawned.
            'origin_yaw': ParameterValue(LaunchConfiguration('yaw'), value_type=float),
        }],
        condition=IfCondition(LaunchConfiguration('spawn_target')),
    )
    cv_target_emulator = Node(
        package='sim',
        executable='cv_target_emulator',
        name='cv_target_emulator',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'noise_pos_stddev': ParameterValue(
                LaunchConfiguration('cv_noise_pos_stddev'), value_type=float
            ),
            'panel_stagger_m': ParameterValue(
                LaunchConfiguration('cv_panel_stagger_m'), value_type=float
            ),
            'dropout_probability': ParameterValue(
                LaunchConfiguration('cv_dropout_probability'), value_type=float
            ),
            'publish_latency_s': ParameterValue(
                LaunchConfiguration('cv_publish_latency_s'), value_type=float
            ),
            'camera_latency_s': ParameterValue(
                LaunchConfiguration('cv_camera_latency_s'), value_type=float
            ),
        }],
        condition=IfCondition(LaunchConfiguration('spawn_target')),
    )

    # --- The MCB's aim planner, standing in for the firmware this gz robot does
    # not run (no mcb_physics): the firmware's AimPlanner on /cv/target_state,
    # falling back to the idle /cv/target look point. cv_head_aim turns its
    # aim into /head_pan_cmd + /head_pitch_cmd so the head tracks detections.
    # Needs thornbots_pkg's auto.launch.py running alongside this (for
    # target_tracker -> target_manager -> /cv/target_state), and the firmware
    # checkout at build time.
    # Same spawn_target gate as cv_target_emulator above. Aim only: nothing fires.
    aim_standin_exe = os.path.join(
        get_package_prefix('sim'), 'lib', 'sim', 'mcb_aim_standin')
    mcb_aim_standin = Node(
        package='sim',
        executable='mcb_aim_standin',
        name='mcb_aim_standin',
        output='screen',
        parameters=[{'use_sim_time': True, 'fire_enabled': False}],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('spawn_target'), "'.lower() in ('true', '1', 'yes') and ",
            str(os.path.exists(aim_standin_exe))])),
    )

    cv_head_aim = Node(
        package='sim',
        executable='cv_head_aim',
        name='cv_head_aim',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('spawn_target')),
    )

    # Sim's entry point releases display resources before RViz shuts ROS down.
    rviz = Node(
        package='sim',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        additional_env=udp_env(),
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # Stands down if the port is taken, e.g. by a test launch's own bridge.
    foxglove = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sim'), 'launch', 'foxglove.launch.py')),
        condition=IfCondition(LaunchConfiguration('foxglove')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('uart_relay_fixture', default_value='false'),
        DeclareLaunchArgument('uart_deterministic', default_value='false'),
        DeclareLaunchArgument('lidar_keyed_noise', default_value='false',
                              description='Lidar noise is drawn per (seed, stamp, beam) in '
                                          'lidar_scan instead of by the unseeded gz generator'),
        DeclareLaunchArgument('uart_pose_consumed', default_value='none',
                              description='Header topic that acks each consumed MCB POSE; '
                                          'physics holds at a delivered POSE until then'),
        DeclareLaunchArgument('uart_epoch_zero', default_value='false'),
        DeclareLaunchArgument('startup_wait_s', default_value='30.0',
                              description='epoch-zero wall limit for the gate and spawn check'),
        DeclareLaunchArgument('verify_epoch_zero_spawn', default_value='false'),
        DeclareLaunchArgument('uart_epoch_zero_ack', default_value='/detector_standin/ready'),
        DeclareLaunchArgument('uart_baud', default_value='115200'),
        DeclareLaunchArgument('mcb_read_delay_ms', default_value='0'),
        DeclareLaunchArgument('mcb_physics', default_value='false'),
        DeclareLaunchArgument('mcb_drive', default_value='stop'),
        DeclareLaunchArgument('firmware_binary', default_value=''),
        DeclareLaunchArgument('mcb_backend', default_value='hosted', choices=['hosted', 'renode']),
        DeclareLaunchArgument('mcb_game_stage', default_value='4'),
        DeclareLaunchArgument('mcb_robot_id', default_value='107'),
        DeclareLaunchArgument('mcb_device_link', default_value=default_mcb_link()),
        DeclareLaunchArgument('mcb_auto_fire', default_value='true'),
        world_arg,
        lockstep_arg,
        model_arg,
        robot_name_arg,
        team_arg,
        x_arg,
        y_arg,
        z_arg,
        yaw_arg,
        gui_arg,
        gz_gui_config_arg,
        rviz_arg,
        foxglove_arg,
        remote_dds_argument(), *dds_environment(),
        *[SetEnvironmentVariable(name, value,
                                 condition=IfCondition(LaunchConfiguration('uart_deterministic')))
          for name, value in udp_env().items()],
        rviz_config_arg,
        camera_arg,
        real_time_factor_arg,
        odom_noise_enabled_arg,
        odom_drift_stddev_arg,
        odom_jitter_stddev_arg,
        odom_jerk_stddev_arg,
        odom_jerk_bias_enabled_arg,
        odom_jerk_bias_x_arg,
        odom_jerk_bias_y_arg,
        odom_slip_ratio_arg,
        pose_emulator_arg,
        spawn_target_arg,
        target_speed_arg,
        target_spin_hz_arg,
        cv_noise_pos_stddev_arg,
        cv_dropout_probability_arg,
        cv_panel_stagger_m_arg,
        cv_publish_latency_s_arg,
        cv_camera_latency_s_arg,
        gz_resource_path,
        gz_ip,
        gz_plugin_path,
        gz_gui_plugin_path,
        OpaqueFunction(function=_world_with_rtf),
        gz_sim,
        clock_bridge,
        uart_clock_bridge,
        scan_bridge,
        lidar_scan,
        joint_state_bridge,
        odom_bridge,
        head_slider_relay,
        cmd_vel_bridge,
        head_pan_bridge,
        set_pose_bridge,
        head_pitch_bridge,
        camera_image_bridge,
        camera_container,
        camera_color_info_bridge,
        camera_depth_info_bridge,
        delayed_spawn_robot,
        delayed_uart_spawn_robot,
        create_failure,
        OpaqueFunction(function=lambda context: [spawn_robot] if
                       context.launch_configurations['uart_epoch_zero'].lower() in
                       ('true', '1', 'yes') else []),
        spawn_failure,
        robot_spawn_ready,
        gz_gui,
        pose_emulator,
        target_driver,
        cv_target_emulator,
        mcb_aim_standin,
        cv_head_aim,
        rviz,
        foxglove,
    ])

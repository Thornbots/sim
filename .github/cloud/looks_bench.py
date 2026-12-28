"""Time to first detection of an opponent that appears outside the camera's view.

The parked robot idles toward its zone. Each trial puts the opponent at a free
map cell in line of sight of the lidar, waits for the first detection and the
first assigned TargetState (or 20 s), then removes it for 9 s.
usage: looks_bench.py <evidence> <lidar_looks true|false> <rtf>
"""
import json
import math
import os
import signal
import subprocess
import sys
import time

from dji_serial_bridge.msg import PanelDetectionArray, TargetState
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformListener
from thornbots_pkg.msg import LidarTrackArray

evidence, looks, rtf = sys.argv[1:4]
log = open(f'{evidence}/stack.log', 'w')
stack = subprocess.Popen(
    ['ros2', 'launch', 'sim', 'e2e.launch.py', 'run_tests:=false', 'stage:=mcb_parked',
     'backend:=hosted', 'headless:=true', 'lockstep:=false', f'real_time_factor:={rtf}',
     f'lidar_looks:={looks}', 'enable_lidar_tracker:=true', 'target_speed:=0.0',
     'target_spin_hz:=0.0'],
    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init()
node = Node('t23_looks', parameter_overrides=[Parameter('use_sim_time', value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
seen = {'detections': [], 'states': [], 'tracks': None, 'map': None}


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


node.create_subscription(PanelDetectionArray, '/cv/panel_detections', lambda m: (
    seen['detections'].append(sec(m.header.stamp)) if m.detections else None), 50)
node.create_subscription(TargetState, '/cv/target_state', lambda m: (
    seen['states'].append(sec(m.header.stamp)) if m.valid else None), 50)
node.create_subscription(LidarTrackArray, '/lidar/tracks',
                         lambda m: seen.update(tracks=m), 10)
node.create_subscription(
    OccupancyGrid, '/map', lambda m: seen.update(map=m),
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def now():
    return node.get_clock().now().nanoseconds * 1e-9


def spin(until, wall=600):
    deadline = time.monotonic() + wall
    while not until():
        if stack.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError('stack exited or stalled')
        rclpy.spin_once(node, timeout_sec=0.05)


def wait(seconds):
    end = now() + seconds
    spin(lambda: now() >= end)


clients = {}


def set_params(target, **values):
    client = clients.setdefault(target, node.create_client(
        SetParameters, f'/{target}/set_parameters'))
    spin(client.service_is_ready)
    request = SetParameters.Request()
    request.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in values.items()]
    assert isinstance(request.parameters[0], ParameterMsg)
    future = client.call_async(request)
    spin(future.done)
    assert all(r.successful for r in future.result().results), future.result()


def pose(frame):
    tf = buffer.lookup_transform('map', frame, rclpy.time.Time()).transform
    q = tf.rotation
    return (tf.translation.x, tf.translation.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))


def place(x, y):
    set_params('target_driver', origin_yaw=0.0, center_x=x, center_y=y,
               path_angle_deg=0.0, half_width=0.001, target_speed=0.0, spin_hz=0.0)


def free_spots(x0, y0, yaw):
    """One robot-sized free cell in line of sight per 30 degree bearing, 1.5-5 m away."""
    m = seen['map']
    res, w, h = m.info.resolution, m.info.width, m.info.height
    ox, oy = m.info.origin.position.x, m.info.origin.position.y

    def blocked(x, y, margin):
        k = int(math.ceil(margin / res))
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        for iy in range(cy - k, cy + k + 1):
            for ix in range(cx - k, cx + k + 1):
                if not (0 <= ix < w and 0 <= iy < h):
                    return True
                v = m.data[iy * w + ix]
                if (v < 0 or v >= 65) and math.hypot(ix - cx, iy - cy) * res <= margin:
                    return True
        return False

    spots = []
    for k in range(12):
        bearing = k * math.pi / 6
        for r in [2.5 + s * d for d in (0, 0.25, 0.5, 0.75, 1.0) for s in (1, -1)] + [4, 4.5, 5]:
            x = x0 + r * math.cos(yaw + bearing)
            y = y0 + r * math.sin(yaw + bearing)
            if not blocked(x, y, 0.55) and not any(
                    blocked(x0 + (x - x0) * f / 40, y0 + (y - y0) * f / 40, 0.12)
                    for f in range(4, 40)):
                spots.append((math.degrees(bearing), r, x, y))
                break
    return spots


status = 1
try:
    spin(lambda: seen['map'] and buffer.can_transform('map', 'camera', rclpy.time.Time()))
    wait(12)
    set_params('mcb_emulator', drive='simple')
    center, still = (0.6, -1.8), 0
    while still < 10:
        x, y, _ = pose('root')
        wait(0.2)
        x1, y1, _ = pose('root')
        still = still + 1 if (math.hypot(x1 - center[0], y1 - center[1]) < 1.0
                              and math.hypot(x1 - x, y1 - y) < 0.02) else 0
        assert now() < 200, 'never parked'
    # e2e.launch.py starts with the remote switch off, which leaves the head command
    # unscheduled; the parked stage turns it on here too.
    set_params('mcb_emulator', drive='stop', auto_fire=True)
    place(0.0, 30.0)
    wait(12)
    x, y, _ = pose('root')
    idle_yaw = pose('camera')[2]
    spots = free_spots(x, y, idle_yaw)
    cx, cy, _ = pose('camera')
    zone = math.atan2(-3.1 - cy, 0.6 - cx)  # e2e_suite's parked idle_zone, (0.6, -3.1)
    assert abs(math.remainder(idle_yaw - zone, 2 * math.pi)) < 0.2, (
        f'the head does not follow the idle look: {idle_yaw}, expected {zone}')
    print('parked', x, y, 'idle camera yaw', idle_yaw, 'spots', spots, flush=True)
    out = open(f'{evidence}/looks.jsonl', 'w')
    for repeat in range(2):
        for bearing, distance, tx, ty in spots:
            yaw = pose('camera')[2]
            before = len(seen['tracks'].tracks) if seen['tracks'] else None
            wall, start = time.monotonic(), now()
            seen['detections'].clear()
            seen['states'].clear()
            place(tx, ty)
            t0 = now()
            spin(lambda: seen['states'] or now() - t0 > 20)
            row = {'looks': looks, 'repeat': repeat, 'bearing_deg': bearing, 'range_m': distance,
                   'at': [tx, ty], 'idle_yaw_offset': math.remainder(yaw - idle_yaw, 2 * math.pi),
                   'tracks_before': before,
                   'first_detection_s': seen['detections'][0] - t0 if seen['detections'] else None,
                   'first_state_s': seen['states'][0] - t0 if seen['states'] else None,
                   'tracks': [[k.id, k.position.x, k.position.y, k.hits, k.label]
                              for k in seen['tracks'].tracks] if seen['tracks'] else None}
            place(0.0, 30.0)
            wait(9 + 6)
            row['rtf'] = (now() - start) / (time.monotonic() - wall)
            out.write(json.dumps(row) + '\n')
            out.flush()
            print(row, flush=True)
    status = 0
finally:
    try:
        os.killpg(stack.pid, signal.SIGINT)
        stack.wait(60)
    except (subprocess.TimeoutExpired, ProcessLookupError):
        os.killpg(stack.pid, signal.SIGKILL)
sys.exit(status)

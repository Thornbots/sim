"""Record lidar tracks beside every robot's true position."""
import json
import math
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from thornbots_pkg.msg import LidarTrackArray
from tf2_ros import Buffer, TransformListener


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


rclpy.init()
node = Node('t23_record', parameter_overrides=[
    rclpy.parameter.Parameter('use_sim_time', value=True)])
out = open(sys.argv[1], 'w')
truth = {}
buffer = Buffer()
listener = TransformListener(buffer, node)


def on_path(name, m):
    truth.setdefault(name, []).append(
        (sec(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y))
    del truth[name][:-300]


def on_tracks(m):
    t = sec(m.header.stamp)
    row = {'t': t, 'latency': node.get_clock().now().nanoseconds * 1e-9 - t, 'truth': {},
           'tracks': [[k.id, k.position.x, k.position.y, k.velocity.x, k.velocity.y,
                       k.width, k.hits, k.label, sec(k.last_return)] for k in m.tracks]}
    for name, rows in truth.items():
        best = min(rows, key=lambda r: abs(r[0] - t))
        if abs(best[0] - t) < 0.05:
            row['truth'][name] = best[1:]
    try:
        tf = buffer.lookup_transform('map', 'root', rclpy.time.Time()).transform
        row['self'] = [tf.translation.x, tf.translation.y]
        q = buffer.lookup_transform('map', 'camera', rclpy.time.Time()).transform.rotation
        row['camera_yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    except Exception:
        pass
    out.write(json.dumps(row) + '\n')
    out.flush()


for name in ('opponent_0', 'opponent_1', 'ally_0'):
    node.create_subscription(
        Odometry, f'/sim/match/{name}/path', lambda m, n=name: on_path(n, m), 50)
node.create_subscription(LidarTrackArray, '/lidar/tracks', on_tracks, 50)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass

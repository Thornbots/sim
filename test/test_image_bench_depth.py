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
import importlib.util
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from dji_serial_bridge.msg import ArmorKeypointsArray, PanelDetectionArray
import rclpy
from sensor_msgs.msg import CameraInfo, Image
import yaml

WIDTH, HEIGHT, NETWORK = 960, 540, 960


def _bench_params():
    path = Path(__file__).parents[1] / 'launch' / 'estimation.launch.py'
    spec = importlib.util.spec_from_file_location('estimation_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.roi_depth_params(
        {'image_width': str(WIDTH), 'image_height': str(HEIGHT)}, NETWORK)


def test_depth_node_answers_a_bench_frame(tmp_path):
    params = tmp_path / 'params.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': _bench_params()}}))
    exe = Path(get_package_prefix('roi_depth_query')) / 'lib/roi_depth_query/roi_depth_node_exe'
    log = tmp_path / 'node.log'
    rclpy.init()
    node = rclpy.create_node('image_bench_depth_test')
    answers = []
    node.create_subscription(PanelDetectionArray, '/cv/panel_detections',
                             lambda msg: answers.append(msg.header.stamp), 10)
    infos = [node.create_publisher(CameraInfo, f'/{name}/camera_info', 10)
             for name in ('depth', 'color')]
    depth_pub = node.create_publisher(Image, '/depth/image_rect_raw', 10)
    keypoint_pub = node.create_publisher(ArmorKeypointsArray, '/cv/armor_keypoints', 10)
    info = CameraInfo(width=WIDTH, height=HEIGHT, d=[0.0] * 5)
    info.k = [700.0, 0.0, WIDTH / 2, 0.0, 700.0, HEIGHT / 2, 0.0, 0.0, 1.0]
    depth = Image(width=WIDTH, height=HEIGHT, encoding='16UC1', step=2 * WIDTH,
                  data=bytes(2 * WIDTH * HEIGHT))
    keypoints = ArmorKeypointsArray()
    with log.open('w') as output:
        process = subprocess.Popen([str(exe), '--ros-args', '--params-file', str(params)],
                                   stdout=output, stderr=subprocess.STDOUT)
        try:
            pubs = [*infos, depth_pub, keypoint_pub]
            deadline = time.monotonic() + 20
            while not all(pub.get_subscription_count() for pub in pubs):
                assert process.poll() is None and time.monotonic() < deadline, log.read_text()
                rclpy.spin_once(node, timeout_sec=0.05)
            for msg in (info, depth, keypoints):
                msg.header.stamp.sec = 1
            # Stay below 8: the node answers a buffer overflow with an empty array.
            for _ in range(6):
                for pub in infos:
                    pub.publish(info)
                depth_pub.publish(depth)
                keypoint_pub.publish(keypoints)
                end = time.monotonic() + 1
                while not answers and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if answers:
                    break
            assert answers, 'the frame got no panel array:\n' + log.read_text()
        finally:
            process.terminate()
            process.wait(timeout=10)
            node.destroy_node()
            rclpy.shutdown()

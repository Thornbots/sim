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
import ctypes
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT.parent / 'realsense-yolov8-nitros-bridge'
MODEL = Path(os.environ.get('ONNX_ARMOR_TEST_MODEL',
                            '/workspaces/isaac_ros-dev/isaac_ros_assets/models/yolo26/'
                            'yolo26s_26_midseason_v4.onnx'))
spec = importlib.util.spec_from_file_location(
    'inference', ROOT / 'scripts/onnx_armor_inference.py')
inference = importlib.util.module_from_spec(spec)
spec.loader.exec_module(inference)


def reference(image, size):
    net_w, net_h = size
    height, width = image.shape[:2]
    scale = min(net_w / width, net_h / height)
    w, h = int(width * scale), int(height * scale)
    x = np.clip((np.arange(w) + 0.5) * width / w - 0.5, 0, width - 1)
    y = np.clip((np.arange(h) + 0.5) * height / h - 0.5, 0, height - 1)
    x0, y0 = x.astype(int), y.astype(int)
    x1, y1 = np.minimum(x0 + 1, width - 1), np.minimum(y0 + 1, height - 1)
    dx, dy = (x - x0)[None, :, None], (y - y0)[:, None, None]
    src = image.astype(float)
    top = src[y0[:, None], x0] * (1 - dx) + src[y0[:, None], x1] * dx
    bottom = src[y1[:, None], x0] * (1 - dx) + src[y1[:, None], x1] * dx
    resized = np.rint(top * (1 - dy) + bottom * dy).clip(0, 255)
    canvas = np.zeros((net_h, net_w, 3))
    ox, oy = (net_w - w) // 2, (net_h - h) // 2
    canvas[oy:oy + h, ox:ox + w] = resized
    return canvas.transpose(2, 0, 1)[None] / 255


class LetterboxTest(unittest.TestCase):
    def test_reference(self):
        rng = np.random.default_rng(123)
        for h, w, size in [(480, 640, (640, 640)), (540, 960, (960, 960)),
                           (540, 960, (960, 544)), (377, 613, (960, 544))]:
            with self.subTest(height=h, width=w, size=size):
                image = rng.integers(0, 256, (h, w, 3), dtype=np.uint8)
                result = inference.letterbox(image, size)
                self.assertEqual(result.shape, (1, 3, size[1], size[0]))
                self.assertEqual(result.dtype, np.float32)
                np.testing.assert_allclose(result, reference(image, size), atol=1.01 / 255)

    def test_input_shape(self):
        for width, height in ((640, 640), (960, 544)):
            self.assertEqual(inference.input_size([
                SimpleNamespace(name='images', shape=[1, 3, height, width])]), (width, height))
        for shape in ([1, 3, 544, 0], [1, 3, 'dynamic', 'dynamic'], [1, 3, 0, 0]):
            with self.subTest(shape=shape), self.assertRaises(ValueError):
                inference.input_size([SimpleNamespace(name='images', shape=shape)])

    def test_real_model_and_decoder(self):
        if not MODEL.is_file() or not (BRIDGE / 'src/yolo26_c.cpp').is_file():
            self.skipTest('real model or decoder source unavailable')
        if not shutil.which('c++'):
            self.skipTest('C++ compiler unavailable')
        try:
            import onnxruntime as ort
        except ImportError:
            self.skipTest('onnxruntime unavailable')
        with tempfile.TemporaryDirectory() as temp:
            lib = Path(temp) / 'decoder.dylib'
            subprocess.run(['c++', '-std=c++17', '-shared', '-fPIC',
                            '-I' + str(BRIDGE / 'include'),
                            str(BRIDGE / 'src/yolo26_decoder.cpp'),
                            str(BRIDGE / 'src/yolo26_c.cpp'), '-o', str(lib)], check=True)
            session = ort.InferenceSession(str(MODEL), providers=['CPUExecutionProvider'])
            width, height = inference.input_size(session.get_inputs())
            self.assertEqual((session.get_outputs()[0].name, session.get_outputs()[0].shape),
                             ('output0', [1, 300, 18]))
            tensor = session.run(['output0'], {'images': np.zeros((1, 3, height, width),
                                                                  np.float32)})[0]
            decoded = inference.decode_output(ctypes.CDLL(str(lib)), tensor, 0.0)
            self.assertGreater(len(decoded), 0)
            row = tensor[0, 0]
            np.testing.assert_allclose(decoded[0, :4],
                                       [(row[0] + row[2]) / 2, (row[1] + row[3]) / 2,
                                        row[2] - row[0], row[3] - row[1]], atol=1e-4)
            np.testing.assert_allclose(decoded[0, 4:], row[4:], atol=1e-5)
            self.assertEqual(len(inference.decode_output(ctypes.CDLL(str(lib)), tensor, 1.1)), 0)
            with self.assertRaises(ValueError):
                inference.decode_output(ctypes.CDLL(str(lib)), tensor[:, :, :6], 0.25)


if __name__ == '__main__':
    unittest.main()

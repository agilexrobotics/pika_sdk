import sys
import unittest
from unittest.mock import Mock, call, patch

from pika.camera.realsense import RealSenseCamera


class RealSenseConfigTest(unittest.TestCase):
    def test_default_device_does_not_require_a_serial_number(self):
        rs = Mock()
        with patch.dict(sys.modules, {"pyrealsense2": rs}):
            camera = RealSenseCamera()
        self.addCleanup(camera.disconnect)

        self.assertTrue(camera.connect())
        config = rs.config.return_value
        config.enable_device.assert_not_called()
        self.assertEqual(config.enable_stream.call_args_list, [
            call(rs.stream.depth, 1280, 720, rs.format.z16, 30),
            call(rs.stream.color, 1280, 720, rs.format.bgr8, 30),
        ])
        rs.pipeline.return_value.start.assert_called_once_with(config)

    def test_explicit_serial_still_selects_one_device(self):
        rs = Mock()
        with patch.dict(sys.modules, {"pyrealsense2": rs}):
            camera = RealSenseCamera(serial_number="00123")
        self.addCleanup(camera.disconnect)

        self.assertTrue(camera.connect())
        rs.config.return_value.enable_device.assert_called_once_with("00123")

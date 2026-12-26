import unittest
from unittest.mock import Mock, patch

import pika


class CameraRetryTest(unittest.TestCase):
    def test_lazy_camera_retries_after_failure_and_disconnect(self):
        for device_type in (pika.ego, pika.gripper, pika.sense):
            for name, cls in (("fisheye", "FisheyeCamera"), ("realsense", "RealSenseCamera")):
                with self.subTest(device=device_type, camera=name):
                    device = device_type()
                    device.serial_comm = Mock()
                    getter = getattr(device, f"get_{name}_camera")

                    failed, working, replacement = Mock(), Mock(), Mock()
                    failed.connect.return_value = False
                    working.connect.return_value = replacement.connect.return_value = True
                    working.is_connected = replacement.is_connected = True

                    with patch(f"pika.camera.{name}.{cls}", side_effect=[failed, working, replacement]):
                        self.assertIsNone(getter())
                        device.is_connected = True
                        self.assertIsNone(getter())
                        self.assertIs(getter(), working)
                        self.assertIs(getter(), working)
                        working.connect.assert_called_once_with()

                        device.disconnect()
                        working.disconnect.assert_called_once_with()
                        working.is_connected = False
                        device.is_connected = True
                        self.assertIs(getter(), replacement)
                        replacement.connect.assert_called_once_with()
                        device.disconnect()

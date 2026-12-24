import runpy
import unittest
from pathlib import Path
from unittest.mock import Mock, patch


FisheyeCamera = runpy.run_path(
    str(Path(__file__).resolve().parents[1] / "pika/camera/fisheye.py")
)["FisheyeCamera"]


class FisheyeTest(unittest.TestCase):
    def test_reader_failure_invalidates_last_frame(self):
        for failure in ((False, None), RuntimeError("read failed")):
            with self.subTest(failure=failure):
                camera = FisheyeCamera()
                frame = object()
                camera.cap = Mock()
                camera.cap.read.side_effect = [(True, frame), failure]
                snapshots = []
                with patch("time.sleep", lambda _: snapshots.append(camera.get_frame())):
                    camera._reading_thread_func()
                self.assertEqual(snapshots, [(True, frame)])
                self.assertEqual(camera.get_frame(), (False, None))

    def test_disconnect_invalidates_last_frame(self):
        camera = FisheyeCamera()
        camera.cap = Mock()
        camera.is_connected = True
        camera.last_image_flag = True
        camera.last_image = object()
        camera.disconnect()
        self.assertEqual(camera.get_frame(), (False, None))
        camera.cap.release.assert_called_once()

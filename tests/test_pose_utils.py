import runpy
import unittest
from pathlib import Path

import numpy as np

# Load the NumPy helpers without importing the camera and tracker drivers.
pose = runpy.run_path(str(Path(__file__).resolve().parents[1] / "pika/tracker/pose_utils.py"))


class PoseConversionTest(unittest.TestCase):
    def test_integer_quaternion_preserves_fractional_translation(self):
        xyz = (0.125, -0.375, 1.75)
        for quat in ((0, 0, 0, 1), (1, 0, 0, 0)):
            with self.subTest(quat=quat):
                matrix = pose["xyzQuaternion2matrix"](*xyz, *quat)
                np.testing.assert_allclose(matrix[:3, 3], xyz)
                np.testing.assert_allclose(pose["matrixToXYZQuaternion"](matrix), xyz + quat)

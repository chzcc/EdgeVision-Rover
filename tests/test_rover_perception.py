import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from rover_memory.types import KeyframePose, Pose3D
from rover_perception.geometry import (
    CameraIntrinsics, check_rgb_depth_sync, normalize_quaternion, optical_to_base_link_pose,
    pixel_to_camera_optical, project_observation_to_map, raw_to_depth_m, transform_point,
)


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.camera = CameraIntrinsics(400, 500, 320, 240, 640, 480, 0.001, 0.2, 5, "cal")

    def test_intrinsic_limits(self):
        for field, value in (
            ("fx", 0), ("fy", math.inf), ("cx", 640), ("cy", -1), ("width", 0),
            ("height", 480.5), ("depth_scale_m_per_unit", math.nan), ("min_depth_m", 0),
            ("max_depth_m", 0.2), ("calibration_id", ""),
        ):
            with self.subTest(field=field), self.assertRaises(ValueError):
                replace(self.camera, **{field: value})

    def test_units_and_invalid_depth(self):
        metres = replace(self.camera, depth_scale_m_per_unit=1.0)
        for raw in (200, 1500, 5000):
            self.assertEqual(raw_to_depth_m(raw, self.camera), raw / 1000)
            self.assertEqual(raw_to_depth_m(raw / 1000, metres), raw / 1000)
        for raw in (0, -1, 199, 5001, math.inf, math.nan):
            self.assertIsNone(raw_to_depth_m(raw, self.camera))

    def test_optical_backprojection_and_alignment(self):
        self.assertEqual(pixel_to_camera_optical(420, 190, 2, self.camera), (0.5, -0.2, 2))
        for u, v, depth in ((-1, 0, 1), (640, 0, 1), (0, 480, 1), (0, 0, math.nan), (0, 0, 6)):
            with self.assertRaises(ValueError):
                pixel_to_camera_optical(u, v, depth, self.camera)
        with self.assertRaises(ValueError):
            pixel_to_camera_optical(320, 240, 2, self.camera, aligned=False)

    def test_optical_axes_to_base(self):
        for x, y, z in ((1, 2, 3), (-4, 2, 1), (0.25, -0.5, 2), (0, 0, 1)):
            self.assertEqual(transform_point((x, y, z), optical_to_base_link_pose()), (z, -x, -y))

    def test_quaternion_and_translation(self):
        q = normalize_quaternion((0, 0, 2, 2))
        pose = Pose3D((1, 3, 5), q)
        for actual, expected in zip(transform_point((2, 1, 3), pose), (0, 5, 8)):
            self.assertAlmostEqual(actual, expected)
        for invalid in ((0, 0, 0, 0), (1, math.inf, 2, 3), (math.nan, 0, 1, 0)):
            with self.assertRaises(ValueError):
                normalize_quaternion(invalid)

    def test_sync_threshold(self):
        stamp = 10**18
        result = check_rgb_depth_sync(stamp, stamp - 33_000_000)
        self.assertTrue(result.in_sync)
        self.assertEqual(result.skew_ms, 33.0)
        self.assertFalse(check_rgb_depth_sync(stamp, stamp + 33_000_001).in_sync)
        self.assertFalse(check_rgb_depth_sync(0, 2_000_000, max_skew_ms=1).in_sync)
        with self.assertRaises(ValueError):
            check_rgb_depth_sync(1.5, 2)

    def test_map_projection_requires_matching_capture(self):
        pose = replace(optical_to_base_link_pose(), xyz_m=(1, 2, 3))
        kf = KeyframePose("map", 0, "frame", 10, pose, "cal")
        args = dict(u=420, v=115, raw_depth=2000, intrinsics=self.camera,
                    keyframe_pose=kf, rgb_stamp_ns=10, depth_stamp_ns=11)
        camera, point = project_observation_to_map(**args)
        self.assertEqual(camera, (0.5, -0.5, 2))
        self.assertEqual(point, (3, 1.5, 3.5))
        for change in (
            dict(aligned=False), dict(depth_stamp_ns=40_000_000), dict(raw_depth=0),
            dict(keyframe_pose=replace(kf, stamp_ns=9)),
            dict(keyframe_pose=replace(kf, calibration_id="old")),
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                project_observation_to_map(**(args | change))

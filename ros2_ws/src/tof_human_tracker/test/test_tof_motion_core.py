import unittest

import numpy as np

from tof_human_tracker.tof_motion_core import (
    PersonTracker,
    ToFMotionDetector,
    cluster_motion_points,
    compact_track_ids,
    depth_grid_to_points,
)


class PointProjectionTest(unittest.TestCase):
    def test_point_norm_matches_radial_distance(self) -> None:
        depth = np.full((8, 8), 2.0, dtype=np.float32)
        points = depth_grid_to_points(depth, 44.0, 46.0)
        np.testing.assert_allclose(np.linalg.norm(points, axis=-1), 2.0, atol=1e-6)
        self.assertLess(points[0, 0, 0], 0.0)
        self.assertGreater(points[0, 0, 1], 0.0)
        self.assertGreater(points[0, 0, 2], 0.0)

    def test_invalid_depth_produces_invalid_point(self) -> None:
        depth = np.ones((2, 2), dtype=np.float32)
        depth[0, 1] = np.nan
        points = depth_grid_to_points(depth, 40.0, 40.0)
        self.assertTrue(np.all(np.isnan(points[0, 1])))


class MotionDetectorTest(unittest.TestCase):
    def make_detector(self, **overrides) -> ToFMotionDetector:
        parameters = {
            "rows": 8,
            "columns": 8,
            "calibration_frames": 3,
            "rotation_deg_ccw": 0,
            "motion_threshold_m": 0.20,
            "minimum_moving_zones": 2,
            "persistence_frames": 2,
            "background_alpha": 0.0,
        }
        parameters.update(overrides)
        return ToFMotionDetector(**parameters)

    def calibrate(self, detector: ToFMotionDetector, depth_mm=2000.0) -> None:
        background = np.full((8, 8), depth_mm, dtype=np.float32)
        for _ in range(3):
            detector.process(background)

    def test_connected_closer_region_triggers_after_persistence(self) -> None:
        detector = self.make_detector()
        self.calibrate(detector)
        foreground = np.full((8, 8), 2000.0, dtype=np.float32)
        foreground[3, 3:5] = 1000.0

        first = detector.process(foreground)
        second = detector.process(foreground)

        self.assertFalse(first.detected)
        self.assertTrue(second.detected)
        self.assertEqual(second.moving_zone_count, 2)
        self.assertEqual(second.person_count, 1)
        self.assertAlmostEqual(second.nearest_motion_m, 1.0)

    def test_adjacent_near_and_far_people_are_separate_3d_clusters(self) -> None:
        detector = self.make_detector(person_cluster_distance_m=0.70)
        self.calibrate(detector, depth_mm=4000.0)
        foreground = np.full((8, 8), 4000.0, dtype=np.float32)
        foreground[3, 2:4] = 1000.0
        foreground[3, 4:6] = 2500.0
        detector.process(foreground)
        result = detector.process(foreground)

        self.assertTrue(result.detected)
        self.assertEqual(result.person_count, 2)
        self.assertEqual(result.moving_zone_count, 4)
        self.assertEqual(set(np.unique(result.person_labels)), {0, 1, 2})

    def test_single_noisy_zone_is_rejected(self) -> None:
        detector = self.make_detector()
        self.calibrate(detector)
        foreground = np.full((8, 8), 2000.0, dtype=np.float32)
        foreground[3, 3] = 1000.0
        for _ in range(4):
            result = detector.process(foreground)
        self.assertFalse(result.detected)
        self.assertEqual(result.moving_zone_count, 0)

    def test_farther_change_does_not_trigger(self) -> None:
        detector = self.make_detector()
        self.calibrate(detector)
        farther = np.full((8, 8), 2000.0, dtype=np.float32)
        farther[2:4, 2:4] = 2600.0
        for _ in range(3):
            result = detector.process(farther)
        self.assertFalse(result.detected)

    def test_new_valid_connected_region_can_trigger(self) -> None:
        detector = self.make_detector()
        invalid_background = np.full((8, 8), np.nan, dtype=np.float32)
        for _ in range(3):
            detector.process(invalid_background)
        foreground = invalid_background.copy()
        foreground[4, 4:6] = 1200.0
        detector.process(foreground)
        result = detector.process(foreground)
        self.assertTrue(result.detected)
        self.assertEqual(result.moving_zone_count, 2)

    def test_reset_requires_new_calibration(self) -> None:
        detector = self.make_detector()
        self.calibrate(detector)
        self.assertIsNotNone(detector.background_m)
        detector.reset()
        result = detector.process(np.full((8, 8), 2000.0, dtype=np.float32))
        self.assertTrue(result.calibrating)
        self.assertIsNone(detector.background_m)


class ClusterDistanceComparisonTest(unittest.TestCase):
    def test_20cm_separates_points_that_30cm_connects(self) -> None:
        points = np.full((2, 2, 3), np.nan, dtype=np.float32)
        points[0, 0] = [0.00, 0.0, 1.0]
        points[0, 1] = [0.10, 0.0, 1.0]
        points[1, 0] = [0.35, 0.0, 1.0]
        points[1, 1] = [0.45, 0.0, 1.0]
        candidates = np.ones((2, 2), dtype=bool)

        labels_20cm, centroids_20cm = cluster_motion_points(
            points, candidates, minimum_size=2, maximum_link_distance_m=0.20
        )
        labels_30cm, centroids_30cm = cluster_motion_points(
            points, candidates, minimum_size=2, maximum_link_distance_m=0.30
        )

        self.assertEqual(len(centroids_20cm), 2)
        self.assertEqual(set(np.unique(labels_20cm)), {1, 2})
        self.assertEqual(len(centroids_30cm), 1)
        self.assertEqual(set(np.unique(labels_30cm)), {1})


class PersonTrackerTest(unittest.TestCase):
    def test_ids_follow_centroids_when_observation_order_changes(self) -> None:
        tracker = PersonTracker(maximum_match_distance_m=0.5, maximum_missed_frames=2)
        first = tracker.update(np.asarray([[0.0, 0.0, 1.0], [1.0, 0.0, 2.0]]))
        second = tracker.update(np.asarray([[1.05, 0.0, 2.0], [0.05, 0.0, 1.0]]))
        np.testing.assert_array_equal(first, [1, 2])
        np.testing.assert_array_equal(second, [2, 1])

    def test_short_missing_period_keeps_track_id(self) -> None:
        tracker = PersonTracker(maximum_match_distance_m=0.5, maximum_missed_frames=2)
        first = tracker.update(np.asarray([[0.0, 0.0, 1.0]]))
        tracker.update(np.empty((0, 3)))
        second = tracker.update(np.asarray([[0.1, 0.0, 1.0]]))
        self.assertEqual(int(first[0]), int(second[0]))

    def test_public_ids_are_compact_and_do_not_accumulate(self) -> None:
        np.testing.assert_array_equal(compact_track_ids([7]), [1])
        np.testing.assert_array_equal(compact_track_ids([7, 12]), [1, 2])
        np.testing.assert_array_equal(compact_track_ids([12]), [1])
        np.testing.assert_array_equal(compact_track_ids([12, 7]), [2, 1])


if __name__ == "__main__":
    unittest.main()

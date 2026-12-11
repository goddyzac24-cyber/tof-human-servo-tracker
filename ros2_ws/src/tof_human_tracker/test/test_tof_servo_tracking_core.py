import math
import unittest

import numpy as np

from tof_human_tracker.feetech_yaw_servo import (
    FeetechYawServo,
    degrees_to_position,
    position_to_degrees,
)
from tof_human_tracker.tof_servo_tracking_core import (
    AbsoluteBearingYawController,
    BoundedYawController,
    RobustScalarFilter,
    ToFPersonCenterTracker,
    bearing_from_fixed_tof_deg,
)


class PersonCenterTrackerTest(unittest.TestCase):
    def make_tracker(self) -> ToFPersonCenterTracker:
        return ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=3,
            rotation_deg_ccw=0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
        )

    @staticmethod
    def centred_person() -> np.ndarray:
        depth = np.full((8, 8), 3000.0, dtype=np.float32)
        depth[2:6, 3:5] = 1000.0
        return depth

    def calibrate(self, tracker: ToFPersonCenterTracker) -> None:
        for _ in range(3):
            result = tracker.process(self.centred_person())
        self.assertFalse(result.calibrating)
        self.assertAlmostEqual(tracker.target_depth_m, 1.0, places=3)

    def test_person_to_right_has_positive_error(self) -> None:
        tracker = self.make_tracker()
        self.calibrate(tracker)
        depth = np.full((8, 8), 3000.0, dtype=np.float32)
        depth[2:6, 5:7] = 1000.0
        result = tracker.process(depth)
        self.assertTrue(result.person_found)
        self.assertGreater(result.horizontal_error_deg, 0.0)
        self.assertGreater(result.person_centroid_xyz[0], 0.0)
        self.assertEqual(int(np.count_nonzero(result.person_mask)), 8)

    def test_person_to_left_has_negative_error(self) -> None:
        tracker = self.make_tracker()
        self.calibrate(tracker)
        depth = np.full((8, 8), 3000.0, dtype=np.float32)
        depth[2:6, 1:3] = 1000.0
        result = tracker.process(depth)
        self.assertTrue(result.person_found)
        self.assertLess(result.horizontal_error_deg, 0.0)

    def test_missing_person_is_not_confused_with_far_wall(self) -> None:
        tracker = self.make_tracker()
        self.calibrate(tracker)
        result = tracker.process(np.full((8, 8), 3000.0, dtype=np.float32))
        self.assertFalse(result.person_found)
        self.assertFalse(np.any(result.person_mask))

    def test_reset_requires_person_calibration_again(self) -> None:
        tracker = self.make_tracker()
        self.calibrate(tracker)
        tracker.reset()
        result = tracker.process(self.centred_person())
        self.assertTrue(result.calibrating)
        self.assertFalse(tracker.calibrated)

    def test_zero_calibration_frames_tracks_nearest_cluster_immediately(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
        )
        depth = np.full((8, 8), 3000.0, dtype=np.float32)
        depth[2:6, 5:7] = 1000.0
        result = tracker.process(depth)
        self.assertFalse(result.calibrating)
        self.assertTrue(result.person_found)
        self.assertGreater(result.horizontal_error_deg, 0.0)
        self.assertEqual(int(np.count_nonzero(result.person_mask)), 8)

    def test_zero_calibration_tracker_keeps_the_same_3d_trajectory(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
        )
        first = np.full((8, 8), 3000.0, dtype=np.float32)
        first[2:4, 5:7] = 1000.0
        acquired = tracker.process(first)
        self.assertGreater(acquired.person_centroid_xyz[0], 0.0)

        second = np.full((8, 8), 3000.0, dtype=np.float32)
        second[2:4, 5:7] = 1050.0
        second[5:7, 1:3] = 700.0
        tracked = tracker.process(second)
        self.assertGreater(tracked.person_centroid_xyz[0], 0.0)

    def test_nearer_person_can_cross_from_right_to_left(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
        )
        first = np.full((8, 8), 3000.0, dtype=np.float32)
        first[2:4, 5:7] = 1000.0
        acquired = tracker.process(first)
        self.assertGreater(acquired.person_column, 3.5)

        crossed = np.full((8, 8), 3000.0, dtype=np.float32)
        crossed[2:4, 1:3] = 1000.0
        crossed[2:4, 5:7] = 2000.0
        result = tracker.process(crossed)
        self.assertLess(result.person_column, 3.5)

    def test_isolated_zone_is_removed_from_display_depth(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            maximum_depth_m=2.0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
        )
        depth = np.full((8, 8), 3000.0, dtype=np.float32)
        depth[2:4, 2:4] = 1000.0
        depth[7, 7] = 500.0
        result = tracker.process(depth)
        self.assertTrue(result.person_found)
        self.assertTrue(np.isnan(result.distance_m[7, 7]))
        self.assertFalse(result.valid_mask[7, 7])
        self.assertTrue(np.all(np.isfinite(result.distance_m[2:4, 2:4])))

    def test_depth_beyond_two_metres_is_ignored(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            maximum_depth_m=2.0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
        )
        result = tracker.process(np.full((8, 8), 2500.0, dtype=np.float32))
        self.assertFalse(result.person_found)
        self.assertFalse(np.any(result.valid_mask))
        self.assertTrue(np.all(np.isnan(result.distance_m)))

    def test_static_ground_and_chair_are_removed_by_background(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            maximum_depth_m=2.0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
            background_frames=3,
            background_threshold_m=0.20,
            ignored_bottom_rows=1,
            minimum_person_rows=2,
        )
        empty_room = np.full((8, 8), 3000.0, dtype=np.float32)
        empty_room[7, :] = 1600.0
        empty_room[3:5, 5:7] = 1200.0
        for _ in range(3):
            result = tracker.process(empty_room)
        self.assertTrue(tracker.background_ready)
        result = tracker.process(empty_room)
        self.assertFalse(result.person_found)
        self.assertFalse(np.any(result.valid_mask))

    def test_new_person_is_detected_after_empty_background_learning(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            maximum_depth_m=2.0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
            background_frames=3,
            background_threshold_m=0.20,
            ignored_bottom_rows=1,
            minimum_person_rows=2,
        )
        empty_room = np.full((8, 8), 3000.0, dtype=np.float32)
        empty_room[7, :] = 1600.0
        for _ in range(3):
            tracker.process(empty_room)
        with_person = empty_room.copy()
        with_person[2:5, 2:4] = 1000.0
        result = tracker.process(with_person)
        self.assertTrue(result.person_found)
        self.assertEqual(int(np.count_nonzero(result.person_mask)), 6)

    def test_single_horizontal_row_is_not_a_person(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            maximum_depth_m=2.0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
            background_frames=0,
            ignored_bottom_rows=0,
            minimum_person_rows=2,
        )
        depth = np.full((8, 8), 3000.0, dtype=np.float32)
        depth[6, 1:7] = 1000.0
        result = tracker.process(depth)
        self.assertFalse(result.person_found)

    def test_new_cluster_requires_three_consistent_frames(self) -> None:
        tracker = ToFPersonCenterTracker(
            rows=8,
            columns=8,
            calibration_frames=0,
            rotation_deg_ccw=0,
            maximum_depth_m=2.0,
            minimum_person_zones=2,
            cluster_distance_m=0.30,
            minimum_person_rows=2,
            minimum_detection_frames=3,
        )
        depth = np.full((8, 8), 3000.0, dtype=np.float32)
        depth[2:5, 2:4] = 1000.0
        self.assertFalse(tracker.process(depth).person_found)
        self.assertFalse(tracker.process(depth).person_found)
        self.assertTrue(tracker.process(depth).person_found)


class FixedToFBearingControlTest(unittest.TestCase):
    def test_bearing_uses_trigonometry_and_mount_offsets(self) -> None:
        bearing = bearing_from_fixed_tof_deg(
            np.array([1.0, 0.0, 2.0], dtype=np.float32),
            servo_offset_x_m=0.5,
            servo_offset_z_m=0.0,
            yaw_offset_deg=2.0,
        )
        self.assertAlmostEqual(bearing, 16.036, places=3)

    def test_servo_left_of_tof_increases_right_target_bearing(self) -> None:
        centred_pivot = bearing_from_fixed_tof_deg(
            np.array([0.5, 0.0, 1.0], dtype=np.float32)
        )
        servo_one_cm_left = bearing_from_fixed_tof_deg(
            np.array([0.5, 0.0, 1.0], dtype=np.float32),
            servo_offset_x_m=-0.01,
        )
        self.assertGreater(servo_one_cm_left, centred_pivot)

    def test_left_bearing_can_be_scaled_without_changing_right(self) -> None:
        left = bearing_from_fixed_tof_deg(
            np.array([-1.0, 0.0, 2.0], dtype=np.float32),
            left_yaw_scale=1.10,
            right_yaw_scale=1.0,
        )
        right = bearing_from_fixed_tof_deg(
            np.array([1.0, 0.0, 2.0], dtype=np.float32),
            left_yaw_scale=1.10,
            right_yaw_scale=1.0,
        )
        self.assertAlmostEqual(left, -29.222, places=3)
        self.assertAlmostEqual(right, 26.565, places=3)

    def test_robust_filter_rejects_one_frame_direction_jump(self) -> None:
        filter_ = RobustScalarFilter(window_size=3, alpha=0.45)
        self.assertEqual(filter_.update(10.0), 10.0)
        self.assertEqual(filter_.update(10.0), 10.0)
        self.assertEqual(filter_.update(-10.0), 10.0)

    def test_robust_filter_resets_after_target_loss(self) -> None:
        filter_ = RobustScalarFilter(window_size=3, alpha=0.45)
        filter_.update(10.0)
        self.assertTrue(math.isnan(filter_.update(float("nan"))))
        self.assertEqual(filter_.update(-8.0), -8.0)

    def test_absolute_controller_does_not_accumulate_sensor_bearing(self) -> None:
        controller = AbsoluteBearingYawController(
            maximum_step_deg=2.0,
            maximum_yaw_deg=45.0,
            deadband_deg=0.1,
        )
        targets = [controller.update(10.0, True).target_yaw_deg for _ in range(6)]
        self.assertEqual(targets, [2.0, 4.0, 6.0, 8.0, 10.0, 10.0])

    def test_absolute_controller_holds_when_person_is_lost(self) -> None:
        controller = AbsoluteBearingYawController(maximum_step_deg=2.0)
        controller.update(10.0, True)
        result = controller.update(float("nan"), False)
        self.assertEqual(result.target_yaw_deg, 2.0)
        self.assertEqual(result.step_deg, 0.0)


class BoundedYawControllerTest(unittest.TestCase):
    def test_deadband_does_not_move(self) -> None:
        controller = BoundedYawController(deadband_deg=3.0)
        result = controller.update(2.0, True)
        self.assertTrue(result.centred)
        self.assertEqual(result.target_yaw_deg, 0.0)

    def test_only_error_beyond_deadband_drives_motion(self) -> None:
        controller = BoundedYawController(
            gain=0.5, deadband_deg=4.0, maximum_step_deg=2.0
        )
        result = controller.update(5.0, True)
        self.assertAlmostEqual(result.step_deg, 0.5)

    def test_step_and_travel_are_limited(self) -> None:
        controller = BoundedYawController(
            gain=1.0,
            deadband_deg=0.0,
            maximum_step_deg=2.0,
            maximum_yaw_deg=5.0,
        )
        first = controller.update(20.0, True)
        second = controller.update(20.0, True)
        third = controller.update(20.0, True)
        fourth = controller.update(20.0, True)
        self.assertEqual(first.target_yaw_deg, 2.0)
        self.assertEqual(second.target_yaw_deg, 4.0)
        self.assertEqual(third.target_yaw_deg, 5.0)
        self.assertTrue(fourth.at_limit)
        self.assertEqual(fourth.target_yaw_deg, 5.0)

    def test_lost_person_holds_position(self) -> None:
        controller = BoundedYawController()
        controller.update(10.0, True)
        result = controller.update(float("nan"), False)
        self.assertEqual(result.target_yaw_deg, controller.target_yaw_deg)
        self.assertEqual(result.step_deg, 0.0)


class ServoConversionTest(unittest.TestCase):
    def test_position_degree_round_trip(self) -> None:
        position = degrees_to_position(180.0)
        self.assertAlmostEqual(position_to_degrees(position), 180.0, delta=0.1)

    def test_relative_command_respects_direction(self) -> None:
        servo = FeetechYawServo(port="unused", physical_direction=-1)
        servo._neutral_angle_deg = 180.0
        command = servo.resolve_command(10.0)
        self.assertAlmostEqual(command.physical_angle_deg, 170.0)

    def test_fixed_calibrated_middle_is_encoder_2048(self) -> None:
        servo = FeetechYawServo(port="unused")
        servo._neutral_angle_deg = position_to_degrees(2048)
        command = servo.resolve_command(0.0)
        self.assertEqual(command.position, 2048)


if __name__ == "__main__":
    unittest.main()

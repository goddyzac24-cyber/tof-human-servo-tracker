"""Point one yaw servo at a person measured by a fixed ToF sensor."""

from __future__ import annotations

import math
import time

import numpy as np
import rclpy
from tof_tracking_msgs.msg import ToFFrame
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Float32MultiArray, String, UInt8MultiArray
from std_srvs.srv import Trigger

from .feetech_yaw_servo import FeetechYawServo
from .tof_servo_tracking_core import (
    AbsoluteBearingYawController,
    RobustScalarFilter,
    ToFPersonCenterTracker,
    bearing_from_fixed_tof_deg,
)


class ToFServoTrackerNode(Node):
    def __init__(self) -> None:
        super().__init__("tof_servo_tracker")
        self.declare_parameter("topic", "/tof/frame")
        self.declare_parameter("calibration_frames", 0)
        self.declare_parameter("rotation_deg_ccw", 270)
        self.declare_parameter("horizontal_fov_deg", 44.064190608084)
        self.declare_parameter("vertical_fov_deg", 45.7153564227393)
        self.declare_parameter("minimum_depth_m", 0.20)
        self.declare_parameter("maximum_depth_m", 2.0)
        self.declare_parameter("person_depth_gate_m", 0.75)
        self.declare_parameter("minimum_person_zones", 2)
        self.declare_parameter("person_cluster_distance_m", 0.30)
        self.declare_parameter("target_depth_alpha", 0.03)
        self.declare_parameter("background_frames", 15)
        self.declare_parameter("background_threshold_m", 0.20)
        self.declare_parameter("ignored_bottom_rows", 1)
        self.declare_parameter("minimum_person_rows", 2)
        self.declare_parameter("minimum_detection_frames", 3)
        self.declare_parameter("deadband_deg", 1.0)
        self.declare_parameter("maximum_step_deg", 6.4)
        self.declare_parameter("maximum_yaw_deg", 45.0)
        self.declare_parameter("command_rate_hz", 5.0)
        self.declare_parameter("servo_offset_x_m", -0.01)
        self.declare_parameter("servo_offset_z_m", 0.0)
        self.declare_parameter("tof_to_servo_yaw_offset_deg", 0.0)
        self.declare_parameter("left_yaw_scale", 1.15)
        self.declare_parameter("right_yaw_scale", 1.25)
        self.declare_parameter("bearing_median_window", 3)
        self.declare_parameter("bearing_smoothing_alpha", 0.45)
        self.declare_parameter("dry_run", True)
        self.declare_parameter("servo_port", "/dev/ttyACM0")
        self.declare_parameter("servo_baudrate", 1_000_000)
        self.declare_parameter("servo_motor_id", 3)
        self.declare_parameter("servo_speed", 160)
        self.declare_parameter("servo_acceleration", 50)
        self.declare_parameter("servo_direction", 1)

        self._tracker: ToFPersonCenterTracker | None = None
        self._controller = AbsoluteBearingYawController(
            deadband_deg=float(self.get_parameter("deadband_deg").value),
            maximum_step_deg=float(self.get_parameter("maximum_step_deg").value),
            maximum_yaw_deg=float(self.get_parameter("maximum_yaw_deg").value),
        )
        self._dry_run = bool(self.get_parameter("dry_run").value)
        self._command_interval = 1.0 / max(
            0.1, float(self.get_parameter("command_rate_hz").value)
        )
        self._maximum_commanded_speed_deg_s = (
            float(self.get_parameter("maximum_step_deg").value)
            * float(self.get_parameter("command_rate_hz").value)
        )
        self._last_control_time = 0.0
        self._last_status_class = ""
        self._desired_yaw_deg = float("nan")
        filter_window = int(self.get_parameter("bearing_median_window").value)
        filter_alpha = float(self.get_parameter("bearing_smoothing_alpha").value)
        self._bearing_filter = RobustScalarFilter(
            window_size=filter_window, alpha=filter_alpha
        )
        self._column_filter = RobustScalarFilter(
            window_size=filter_window, alpha=filter_alpha
        )
        self._servo: FeetechYawServo | None = None
        if self._dry_run:
            self.get_logger().warning(
                "DRY RUN: tracking is active but no servo commands will be sent"
            )
        else:
            self._servo = FeetechYawServo(
                port=str(self.get_parameter("servo_port").value),
                baudrate=int(self.get_parameter("servo_baudrate").value),
                motor_id=int(self.get_parameter("servo_motor_id").value),
                speed=int(self.get_parameter("servo_speed").value),
                acceleration=int(self.get_parameter("servo_acceleration").value),
                physical_direction=int(self.get_parameter("servo_direction").value),
            )
            neutral = self._servo.open()
            self.get_logger().info(
                f"STS3215 yaw servo ready; fixed calibrated middle "
                f"{neutral:.2f} deg (encoder 2048)"
            )

        self._status_publisher = self.create_publisher(
            String, "/tof_servo/status", 10
        )
        self._found_publisher = self.create_publisher(
            Bool, "/tof_servo/person_found", 10
        )
        self._error_publisher = self.create_publisher(
            Float32, "/tof_servo/horizontal_error_deg", 10
        )
        self._target_publisher = self.create_publisher(
            Float32, "/tof_servo/target_yaw_deg", 10
        )
        self._column_publisher = self.create_publisher(
            Float32, "/tof_servo/person_column", 10
        )
        self._distance_publisher = self.create_publisher(
            Float32MultiArray, "/tof_servo/distance_m", qos_profile_sensor_data
        )
        self._mask_publisher = self.create_publisher(
            UInt8MultiArray, "/tof_servo/person_mask", qos_profile_sensor_data
        )
        self._subscription = self.create_subscription(
            ToFFrame,
            str(self.get_parameter("topic").value),
            self._on_frame,
            qos_profile_sensor_data,
        )
        self._reset_service = self.create_service(
            Trigger, "/tof_servo/recalibrate", self._recalibrate
        )
        if int(self.get_parameter("background_frames").value) > 0:
            self.get_logger().info(
                "Keep the ToF view empty while the fixed background is learned"
            )
        elif int(self.get_parameter("calibration_frames").value) == 0:
            self.get_logger().info(
                "No startup person calibration; fixed-ToF trigonometric bearing "
                "control starts immediately"
            )
        else:
            self.get_logger().info(
                "Sit in the centre and remain still while the startup ToF frames "
                "are calibrated"
            )
        self.get_logger().info(
            "Yaw command limit: "
            f"{self._maximum_commanded_speed_deg_s:.1f} deg/s "
            f"({float(self.get_parameter('maximum_step_deg').value):.1f} deg/update "
            f"at {float(self.get_parameter('command_rate_hz').value):.1f} Hz)"
        )

    def _new_tracker(self, rows: int, columns: int) -> ToFPersonCenterTracker:
        return ToFPersonCenterTracker(
            rows=rows,
            columns=columns,
            calibration_frames=int(self.get_parameter("calibration_frames").value),
            rotation_deg_ccw=int(self.get_parameter("rotation_deg_ccw").value),
            horizontal_fov_deg=float(
                self.get_parameter("horizontal_fov_deg").value
            ),
            vertical_fov_deg=float(self.get_parameter("vertical_fov_deg").value),
            minimum_depth_m=float(self.get_parameter("minimum_depth_m").value),
            maximum_depth_m=float(self.get_parameter("maximum_depth_m").value),
            depth_gate_m=float(self.get_parameter("person_depth_gate_m").value),
            minimum_person_zones=int(
                self.get_parameter("minimum_person_zones").value
            ),
            cluster_distance_m=float(
                self.get_parameter("person_cluster_distance_m").value
            ),
            target_depth_alpha=float(
                self.get_parameter("target_depth_alpha").value
            ),
            background_frames=int(self.get_parameter("background_frames").value),
            background_threshold_m=float(
                self.get_parameter("background_threshold_m").value
            ),
            ignored_bottom_rows=int(
                self.get_parameter("ignored_bottom_rows").value
            ),
            minimum_person_rows=int(
                self.get_parameter("minimum_person_rows").value
            ),
            minimum_detection_frames=int(
                self.get_parameter("minimum_detection_frames").value
            ),
        )

    def _recalibrate(self, _request, response):
        if self._tracker is not None:
            self._tracker.reset()
        self._last_control_time = 0.0
        self._desired_yaw_deg = float("nan")
        self._bearing_filter.reset()
        self._column_filter.reset()
        response.success = True
        if int(self.get_parameter("background_frames").value) > 0:
            response.message = "Relearning empty background; keep the ToF view clear"
        elif int(self.get_parameter("calibration_frames").value) == 0:
            response.message = (
                "Target tracker reset; fixed middle and current yaw command unchanged"
            )
        else:
            response.message = "Recalibrating: sit still in the centre"
        self.get_logger().info(response.message)
        return response

    def _publish_arrays(self, result) -> None:
        distance_message = Float32MultiArray()
        distance_message.data = np.nan_to_num(
            result.distance_m, nan=0.0
        ).astype(np.float32).reshape(-1).tolist()
        self._distance_publisher.publish(distance_message)
        mask_message = UInt8MultiArray()
        mask_message.data = result.person_mask.astype(np.uint8).reshape(-1).tolist()
        self._mask_publisher.publish(mask_message)

    def _publish_state(self, result, status: str) -> None:
        status_message = String()
        status_message.data = status
        self._status_publisher.publish(status_message)
        found_message = Bool()
        found_message.data = bool(result.person_found)
        self._found_publisher.publish(found_message)
        error_message = Float32()
        error_message.data = float(self._desired_yaw_deg)
        self._error_publisher.publish(error_message)
        target_message = Float32()
        target_message.data = float(self._controller.target_yaw_deg)
        self._target_publisher.publish(target_message)
        column_message = Float32()
        column_message.data = float(self._column_filter.value)
        self._column_publisher.publish(column_message)
        self._publish_arrays(result)

    def _on_frame(self, message: ToFFrame) -> None:
        rows = int(message.rows)
        columns = int(message.columns)
        if rows <= 0 or columns <= 0 or len(message.distance_mm) != rows * columns:
            self.get_logger().warning("Ignoring malformed ToF frame")
            return
        if self._tracker is None or self._tracker.input_shape != (rows, columns):
            self._tracker = self._new_tracker(rows, columns)
            self._controller.reset()
            self._bearing_filter.reset()
            self._column_filter.reset()
            self._last_control_time = 0.0

        grid = np.asarray(message.distance_mm, dtype=np.float32).reshape(rows, columns)
        result = self._tracker.process(grid)
        raw_bearing_deg = bearing_from_fixed_tof_deg(
            result.person_centroid_xyz,
            servo_offset_x_m=float(self.get_parameter("servo_offset_x_m").value),
            servo_offset_z_m=float(self.get_parameter("servo_offset_z_m").value),
            yaw_offset_deg=float(
                self.get_parameter("tof_to_servo_yaw_offset_deg").value
            ),
            left_yaw_scale=float(self.get_parameter("left_yaw_scale").value),
            right_yaw_scale=float(self.get_parameter("right_yaw_scale").value),
        )
        if math.isfinite(raw_bearing_deg):
            self._desired_yaw_deg = self._bearing_filter.update(raw_bearing_deg)
            self._column_filter.update(float(result.person_column))
        else:
            self._desired_yaw_deg = float("nan")
            self._bearing_filter.reset()
            self._column_filter.reset()
        if result.calibrating:
            percent = int(round(result.calibration_progress * 100.0))
            status = f"LEARNING EMPTY BACKGROUND {percent}% - KEEP CLEAR"
            status_class = "calibrating"
        elif not result.person_found or not math.isfinite(self._desired_yaw_deg):
            status = "PERSON LOST - SERVO HOLDING"
            status_class = "lost"
        else:
            now = time.monotonic()
            if now - self._last_control_time >= self._command_interval:
                control = self._controller.update(
                    self._desired_yaw_deg, result.person_found
                )
                self._last_control_time = now
                if abs(control.step_deg) > 1e-6 and self._servo is not None:
                    self._servo.write_relative_yaw(control.target_yaw_deg)
            else:
                control = None

            bounded_desired = float(
                np.clip(
                    self._desired_yaw_deg,
                    -self._controller.maximum_yaw_deg,
                    self._controller.maximum_yaw_deg,
                )
            )
            remaining = bounded_desired - self._controller.target_yaw_deg
            if abs(self._desired_yaw_deg) > self._controller.maximum_yaw_deg:
                status = "YAW LIMIT REACHED"
                status_class = "limit"
            elif abs(remaining) <= self._controller.deadband_deg:
                status = "SERVO AIMED AT PERSON"
                status_class = "aimed"
            elif remaining > 0.0:
                status = "PERSON RIGHT - SERVO TURNING RIGHT"
                status_class = "right"
            else:
                status = "PERSON LEFT - SERVO TURNING LEFT"
                status_class = "left"

        self._publish_state(result, status)
        if status_class != self._last_status_class:
            mode = "dry-run" if self._dry_run else "hardware"
            error_text = (
                f", bearing {self._desired_yaw_deg:+.1f} deg"
                if math.isfinite(self._desired_yaw_deg)
                else ""
            )
            self.get_logger().info(
                f"{status} [{mode}], yaw target "
                f"{self._controller.target_yaw_deg:+.1f} deg{error_text}"
            )
            self._last_status_class = status_class

    def destroy_node(self):
        if self._servo is not None:
            self._servo.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ToFServoTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()

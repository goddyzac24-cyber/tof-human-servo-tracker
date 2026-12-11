"""View fixed-ToF person bearing and absolute servo yaw status."""

from __future__ import annotations

from datetime import datetime
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Float32MultiArray, String, UInt8MultiArray
from std_srvs.srv import Trigger

from .tof_motion_core import depth_grid_to_points
from .tof_motion_viewer_node import PointCloudRenderer


class ToFServoTrackerViewerNode(Node):
    def __init__(self) -> None:
        super().__init__("tof_servo_tracker_viewer")
        self.declare_parameter("width", 1520)
        self.declare_parameter("height", 720)
        self.declare_parameter("minimum_depth_m", 0.20)
        self.declare_parameter("maximum_depth_m", 2.0)
        self.declare_parameter("horizontal_fov_deg", 44.064190608084)
        self.declare_parameter("vertical_fov_deg", 45.7153564227393)
        self.declare_parameter("project_root", "")
        self.declare_parameter("snapshot_dir", "outputs/tof_servo")
        self._width = int(self.get_parameter("width").value)
        self._height = int(self.get_parameter("height").value)
        self._left_width = self._width // 2
        self._right_width = self._width - self._left_width
        self._point_renderer = PointCloudRenderer(
            self._right_width,
            self._height,
            float(self.get_parameter("maximum_depth_m").value),
            float(self.get_parameter("horizontal_fov_deg").value),
            float(self.get_parameter("vertical_fov_deg").value),
        )
        self._distance = np.zeros((8, 8), dtype=np.float32)
        self._mask = np.zeros((8, 8), dtype=bool)
        self._status = "WAITING FOR TOF DATA"
        self._person_found = False
        self._error_deg = float("nan")
        self._target_yaw_deg = 0.0
        self._person_column = float("nan")
        self._latest_image = None
        self._window = "ROS 2 Fixed-ToF Servo Bearing Tracker"
        self._gui_available = not any(
            "GUI:" in line and "NONE" in line
            for line in cv2.getBuildInformation().splitlines()
        )
        self._tk_root = None
        self._tk_label = None
        self._tk_photo = None
        if self._gui_available:
            cv2.namedWindow(self._window, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(self._window, self._width, self._height)
        else:
            import tkinter as tk

            self._tk_root = tk.Tk()
            self._tk_root.title(self._window)
            self._tk_label = tk.Label(self._tk_root, background="black")
            self._tk_label.pack(fill="both", expand=True)
            self._tk_root.bind("<KeyPress-r>", lambda _: self._request_reset())
            self._tk_root.bind("<KeyPress-R>", lambda _: self._request_reset())
            self._tk_root.bind("<KeyPress-s>", lambda _: self._save())
            self._tk_root.bind("<KeyPress-S>", lambda _: self._save())
            self._tk_root.bind("<KeyPress-q>", lambda _: rclpy.shutdown())
            self._tk_root.bind("<KeyPress-Q>", lambda _: rclpy.shutdown())

        self.create_subscription(
            Float32MultiArray,
            "/tof_servo/distance_m",
            self._on_distance,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            UInt8MultiArray,
            "/tof_servo/person_mask",
            self._on_mask,
            qos_profile_sensor_data,
        )
        self.create_subscription(String, "/tof_servo/status", self._on_status, 10)
        self.create_subscription(
            Bool, "/tof_servo/person_found", self._on_found, 10
        )
        self.create_subscription(
            Float32, "/tof_servo/horizontal_error_deg", self._on_error, 10
        )
        self.create_subscription(
            Float32, "/tof_servo/target_yaw_deg", self._on_yaw, 10
        )
        self.create_subscription(
            Float32, "/tof_servo/person_column", self._on_column, 10
        )
        self._reset_client = self.create_client(Trigger, "/tof_servo/recalibrate")
        self._timer = self.create_timer(1.0 / 30.0, self._display)

    @staticmethod
    def _reshape_square(data, dtype) -> np.ndarray | None:
        values = np.asarray(data, dtype=dtype)
        side = int(round(math.sqrt(len(values))))
        if side <= 0 or side * side != len(values):
            return None
        return values.reshape(side, side)

    def _on_distance(self, message: Float32MultiArray) -> None:
        values = self._reshape_square(message.data, np.float32)
        if values is not None:
            self._distance = values

    def _on_mask(self, message: UInt8MultiArray) -> None:
        values = self._reshape_square(message.data, np.uint8)
        if values is not None:
            self._mask = values.astype(bool)

    def _on_status(self, message: String) -> None:
        self._status = message.data

    def _on_found(self, message: Bool) -> None:
        self._person_found = message.data

    def _on_error(self, message: Float32) -> None:
        self._error_deg = float(message.data)

    def _on_yaw(self, message: Float32) -> None:
        self._target_yaw_deg = float(message.data)

    def _on_column(self, message: Float32) -> None:
        self._person_column = float(message.data)

    def _request_reset(self) -> None:
        if self._reset_client.service_is_ready():
            self._reset_client.call_async(Trigger.Request())
        else:
            self.get_logger().warning("Tracker reset service is not ready")

    def _save(self) -> None:
        if self._latest_image is None:
            return
        root = Path(str(self.get_parameter("project_root").value)).expanduser()
        target = Path(str(self.get_parameter("snapshot_dir").value)).expanduser()
        if not target.is_absolute():
            target = root / target
        target.mkdir(parents=True, exist_ok=True)
        path = target / (
            datetime.now().strftime("tof_servo_%Y%m%d_%H%M%S_%f") + ".png"
        )
        cv2.imwrite(str(path), self._latest_image)
        self.get_logger().info(f"Saved {path}")

    def _render(self) -> np.ndarray:
        image = np.full(
            (self._height, self._left_width, 3), (18, 20, 25), np.uint8
        )
        cv2.rectangle(image, (0, 0), (self._left_width, 138), (10, 11, 15), -1)
        cv2.putText(
            image,
            "Fixed ToF -> Absolute Servo Bearing",
            (20, 36),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.82,
            (245, 245, 245),
            2,
            cv2.LINE_AA,
        )
        status_color = (
            (40, 220, 90)
            if self._status == "SERVO AIMED AT PERSON"
            else (0, 190, 255)
            if self._status.startswith("CALIBRATING")
            else (50, 80, 255)
        )
        cv2.putText(
            image,
            self._status,
            (20, 76),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            status_color,
            2,
            cv2.LINE_AA,
        )
        error_text = f"{self._error_deg:+.1f} deg" if math.isfinite(self._error_deg) else "--"
        cv2.putText(
            image,
            f"Person bearing: {error_text}     Commanded yaw: {self._target_yaw_deg:+.1f} deg",
            (20, 113),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.59,
            (210, 215, 225),
            1,
            cv2.LINE_AA,
        )

        rows, columns = self._distance.shape
        available_height = self._height - 190
        grid_size = min(self._left_width - 80, available_height)
        cell = max(1, grid_size // max(rows, columns))
        grid_width = cell * columns
        grid_height = cell * rows
        x0 = (self._left_width - grid_width) // 2
        y0 = 150 + (available_height - grid_height) // 2
        minimum = float(self.get_parameter("minimum_depth_m").value)
        maximum = float(self.get_parameter("maximum_depth_m").value)
        normalized = np.clip(
            (self._distance - minimum) / max(1e-6, maximum - minimum), 0.0, 1.0
        )
        colored = cv2.applyColorMap(
            (normalized * 255.0).astype(np.uint8), cv2.COLORMAP_TURBO
        )
        colored[self._distance <= 0.0] = (0, 0, 0)
        grid = cv2.resize(colored, (grid_width, grid_height), interpolation=cv2.INTER_NEAREST)
        image[y0 : y0 + grid_height, x0 : x0 + grid_width] = grid

        for row in range(rows):
            for column in range(columns):
                left = x0 + column * cell
                top = y0 + row * cell
                color = (80, 245, 100) if self._mask[row, column] else (50, 55, 65)
                thickness = 3 if self._mask[row, column] else 1
                cv2.rectangle(
                    image,
                    (left, top),
                    (left + cell, top + cell),
                    color,
                    thickness,
                )
                if self._distance[row, column] > 0.0:
                    cv2.putText(
                        image,
                        f"{self._distance[row, column]:.1f}",
                        (left + 4, top + cell // 2 + 6),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.36,
                        (245, 245, 245),
                        1,
                        cv2.LINE_AA,
                    )

        centre_x = x0 + grid_width // 2
        # The yellow centre is the fixed ToF forward axis (zero bearing).
        cv2.line(image, (centre_x, y0), (centre_x, y0 + grid_height), (0, 255, 255), 3)
        if self._person_found and math.isfinite(self._person_column):
            person_x = int(round(x0 + (self._person_column + 0.5) * cell))
            cv2.line(
                image,
                (person_x, y0),
                (person_x, y0 + grid_height),
                (255, 255, 0),
                3,
            )
        cv2.putText(
            image,
            "Yellow: fixed ToF 0 deg   Cyan: detected person bearing   Green: person zones",
            (20, self._height - 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (195, 200, 210),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            image,
            "R: relearn empty background   S: save   Q/Esc: quit",
            (20, self._height - 17),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (165, 170, 180),
            1,
            cv2.LINE_AA,
        )
        points_grid = depth_grid_to_points(
            np.where(self._distance > 0.0, self._distance, np.nan),
            float(self.get_parameter("horizontal_fov_deg").value),
            float(self.get_parameter("vertical_fov_deg").value),
        )
        finite = np.all(np.isfinite(points_grid), axis=-1)
        points = points_grid[finite]
        person_ids = self._mask[finite].astype(np.int32)
        selected_distances = self._distance[self._mask & (self._distance > 0.0)]
        nearest_m = (
            float(np.nanmedian(selected_distances))
            if len(selected_distances)
            else float("nan")
        )
        point_view = self._point_renderer.render(
            points,
            person_ids,
            status=self._status,
            detected=self._person_found,
            nearest_m=nearest_m,
            moving_zones=int(np.count_nonzero(self._mask)),
            title="Fixed-ToF 3D Target View",
        )
        cv2.rectangle(
            point_view,
            (0, self._height - 66),
            (self._right_width, self._height),
            (20, 22, 28),
            -1,
        )
        cv2.putText(
            point_view,
            "Red: selected person   Blue: other valid clusters",
            (16, self._height - 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (195, 200, 210),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            point_view,
            "Axes: +X right, +Y up, +Z forward (maximum 2 m)",
            (16, self._height - 17),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            (165, 170, 180),
            1,
            cv2.LINE_AA,
        )

        combined = np.full((self._height, self._width, 3), (10, 11, 15), np.uint8)
        combined[:, : self._left_width] = image
        combined[:, self._left_width :] = point_view
        cv2.line(
            combined,
            (self._left_width, 0),
            (self._left_width, self._height),
            (90, 95, 105),
            2,
        )
        return combined

    def _display(self) -> None:
        self._latest_image = self._render()
        if self._gui_available:
            cv2.imshow(self._window, self._latest_image)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                rclpy.shutdown()
            elif key in (ord("r"), ord("R")):
                self._request_reset()
            elif key in (ord("s"), ord("S")):
                self._save()
        else:
            from PIL import Image as PILImage, ImageTk

            rgb = cv2.cvtColor(self._latest_image, cv2.COLOR_BGR2RGB)
            self._tk_photo = ImageTk.PhotoImage(PILImage.fromarray(rgb))
            self._tk_label.configure(image=self._tk_photo)
            try:
                self._tk_root.update_idletasks()
                self._tk_root.update()
            except Exception:
                pass

    def destroy_node(self):
        if self._gui_available:
            cv2.destroyAllWindows()
        elif self._tk_root is not None:
            try:
                self._tk_root.destroy()
            except Exception:
                pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ToFServoTrackerViewerNode()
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

"""OpenCV 3-D point-cloud viewer for the ToF-only motion detector."""

from __future__ import annotations

from datetime import datetime
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, String, UInt16
from std_srvs.srv import Trigger


PERSON_COLORS = (
    (50, 70, 255),
    (60, 220, 80),
    (230, 80, 230),
    (40, 210, 255),
    (255, 130, 40),
    (170, 80, 255),
    (80, 230, 210),
    (220, 180, 60),
)


def _unit(vector: np.ndarray) -> np.ndarray:
    length = float(np.linalg.norm(vector))
    return vector / length if length > 0.0 else vector


class PointCloudRenderer:
    """Render sparse sensor-centred XYZ points using a fixed virtual camera."""

    def __init__(
        self,
        width: int,
        height: int,
        maximum_depth_m: float,
        horizontal_fov_deg: float,
        vertical_fov_deg: float,
    ) -> None:
        self.width = width
        self.height = height
        self.maximum_depth_m = maximum_depth_m
        self.horizontal_fov_deg = horizontal_fov_deg
        self.vertical_fov_deg = vertical_fov_deg
        scale = maximum_depth_m
        self.camera = np.asarray([0.85 * scale, 0.60 * scale, -0.85 * scale])
        self.target = np.asarray([0.0, 0.0, 0.48 * scale])
        self.forward = _unit(self.target - self.camera)
        self.right = _unit(np.cross(np.asarray([0.0, 1.0, 0.0]), self.forward))
        self.up = _unit(np.cross(self.forward, self.right))
        self.focal = min(width, height) * 1.05

    def project(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        values = np.atleast_2d(np.asarray(points, dtype=np.float64))
        relative = values - self.camera
        camera_x = relative @ self.right
        camera_y = relative @ self.up
        camera_z = relative @ self.forward
        safe_z = np.maximum(camera_z, 1e-4)
        pixels = np.column_stack(
            (
                self.width * 0.5 + self.focal * camera_x / safe_z,
                self.height * 0.56 - self.focal * camera_y / safe_z,
            )
        )
        return pixels, camera_z

    def line(
        self,
        image: np.ndarray,
        start: np.ndarray,
        end: np.ndarray,
        color: tuple[int, int, int],
        thickness: int = 1,
    ) -> None:
        pixels, camera_z = self.project(np.stack((start, end)))
        if np.all(camera_z > 0):
            cv2.line(
                image,
                tuple(np.round(pixels[0]).astype(int)),
                tuple(np.round(pixels[1]).astype(int)),
                color,
                thickness,
                cv2.LINE_AA,
            )

    def _draw_reference(self, image: np.ndarray) -> None:
        depth = self.maximum_depth_m
        lateral = depth * math.tan(math.radians(self.horizontal_fov_deg) / 2.0)
        grid_color = (50, 55, 64)
        for z in np.linspace(0.0, depth, 9):
            self.line(
                image,
                np.asarray([-lateral, 0.0, z]),
                np.asarray([lateral, 0.0, z]),
                grid_color,
            )
        for x in np.linspace(-lateral, lateral, 9):
            self.line(
                image,
                np.asarray([x, 0.0, 0.0]),
                np.asarray([x, 0.0, depth]),
                grid_color,
            )

        origin = np.zeros(3)
        axis_length = min(0.7, depth * 0.25)
        self.line(image, origin, np.asarray([axis_length, 0.0, 0.0]), (80, 80, 255), 2)
        self.line(image, origin, np.asarray([0.0, axis_length, 0.0]), (80, 255, 80), 2)
        self.line(image, origin, np.asarray([0.0, 0.0, axis_length]), (255, 140, 60), 2)

        horizontal = math.radians(self.horizontal_fov_deg) / 2.0
        vertical = math.radians(self.vertical_fov_deg) / 2.0
        rays = []
        for sign_x in (-1.0, 1.0):
            for sign_y in (-1.0, 1.0):
                ray = np.asarray(
                    [sign_x * math.tan(horizontal), sign_y * math.tan(vertical), 1.0]
                )
                rays.append(_unit(ray) * depth)
        for corner in rays:
            self.line(image, origin, corner, (70, 70, 100), 1)
        for first, second in ((0, 1), (0, 2), (1, 3), (2, 3)):
            self.line(image, rays[first], rays[second], (70, 70, 100), 1)

        origin_pixel, _ = self.project(origin)
        cv2.circle(
            image,
            tuple(np.round(origin_pixel[0]).astype(int)),
            7,
            (60, 220, 90),
            -1,
            cv2.LINE_AA,
        )

    def render(
        self,
        points: np.ndarray,
        person_ids: np.ndarray,
        *,
        status: str,
        detected: bool,
        nearest_m: float,
        moving_zones: int,
        title: str = "ToF-only 3D Motion Monitor",
    ) -> np.ndarray:
        image = np.full((self.height, self.width, 3), (20, 22, 28), dtype=np.uint8)
        cv2.rectangle(image, (0, 0), (self.width, 104), (12, 13, 17), -1)
        self._draw_reference(image)

        points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        person_ids = np.asarray(person_ids, dtype=np.int32).reshape(-1)
        if len(points):
            pixels, camera_depth = self.project(points)
            order = np.argsort(camera_depth)[::-1]
            for index in order:
                if camera_depth[index] <= 0:
                    continue
                pixel = tuple(np.round(pixels[index]).astype(int))
                if not (0 <= pixel[0] < self.width and 104 <= pixel[1] < self.height):
                    continue
                sensor_distance = float(np.linalg.norm(points[index]))
                person_id = int(person_ids[index])
                if person_id > 0:
                    radius = int(np.clip(4.5 - sensor_distance * 0.55, 2.0, 4.0))
                    color = PERSON_COLORS[(person_id - 1) % len(PERSON_COLORS)]
                    cv2.circle(image, pixel, radius + 2, (235, 235, 235), 1, cv2.LINE_AA)
                    cv2.circle(image, pixel, radius, color, -1, cv2.LINE_AA)
                else:
                    radius = int(np.clip(3.2 - sensor_distance * 0.30, 1.0, 3.0))
                    ratio = np.clip(sensor_distance / self.maximum_depth_m, 0.0, 1.0)
                    color = (
                        int(255 - 70 * ratio),
                        int(205 - 80 * ratio),
                        int(70 + 40 * ratio),
                    )
                    cv2.circle(image, pixel, radius, color, -1, cv2.LINE_AA)

            for person_id in sorted(set(person_ids.tolist()) - {0}):
                person_points = points[person_ids == person_id]
                centroid = np.mean(person_points, axis=0)
                centroid_pixel, centroid_depth = self.project(centroid)
                if centroid_depth[0] <= 0:
                    continue
                position = tuple(np.round(centroid_pixel[0]).astype(int))
                distance = float(np.median(np.linalg.norm(person_points, axis=1)))
                color = PERSON_COLORS[(person_id - 1) % len(PERSON_COLORS)]
                cv2.putText(
                    image,
                    f"P{person_id}  {distance:.2f} m",
                    (position[0] + 8, position[1] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    color,
                    2,
                    cv2.LINE_AA,
                )

        if status.startswith("CALIBRATING"):
            status_color = (0, 190, 255)
        elif detected:
            status_color = (40, 40, 255)
        else:
            status_color = (70, 220, 90)
        cv2.putText(
            image,
            title,
            (18, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.84,
            (245, 245, 245),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            image,
            status or "WAITING FOR TOF DATA",
            (18, 69),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.82,
            status_color,
            2,
            cv2.LINE_AA,
        )
        nearest_text = f"{nearest_m:.2f} m" if math.isfinite(nearest_m) else "-- m"
        cv2.putText(
            image,
            f"Nearest motion: {nearest_text}   People: {len(set(person_ids.tolist()) - {0})}   Moving zones: {moving_zones}",
            (18, 94),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.56,
            (205, 208, 215),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            image,
            "Blue: room points   Different colors: tracked people   R: relearn room   S: save   Q: quit",
            (16, self.height - 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (190, 195, 205),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            image,
            "Sensor-centred axes: +X right, +Y up, +Z forward",
            (16, self.height - 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (155, 160, 170),
            1,
            cv2.LINE_AA,
        )
        return image


def decode_person_cloud(message: PointCloud2) -> tuple[np.ndarray, np.ndarray]:
    """Decode XYZ and compact person IDs from current or legacy motion clouds."""
    values = []
    available_fields = {field.name for field in message.fields}
    has_person_id = "person_id" in available_fields
    requested_fields = (
        ("x", "y", "z", "intensity", "person_id")
        if has_person_id
        else ("x", "y", "z", "intensity")
    )
    for point in point_cloud2.read_points(
        message,
        field_names=requested_fields,
        skip_nans=True,
    ):
        intensity = float(point[3])
        values.append(
            [
                float(point[0]),
                float(point[1]),
                float(point[2]),
                float(point[4])
                if has_person_id
                else (1.0 if intensity > 0.5 else 0.0),
            ]
        )
    if not values:
        return np.empty((0, 3), dtype=np.float32), np.empty(0, dtype=np.int32)
    array = np.asarray(values, dtype=np.float32)
    return array[:, :3], array[:, 3].astype(np.int32)


class ToFMotionViewerNode(Node):
    def __init__(self) -> None:
        super().__init__("tof_motion_viewer")
        self.declare_parameter("width", 1000)
        self.declare_parameter("height", 720)
        self.declare_parameter("maximum_depth_m", 4.0)
        self.declare_parameter("horizontal_fov_deg", 44.064190608084)
        self.declare_parameter("vertical_fov_deg", 45.7153564227393)
        self.declare_parameter("project_root", "")
        self.declare_parameter("snapshot_dir", "outputs/tof_motion")

        self._renderer = PointCloudRenderer(
            int(self.get_parameter("width").value),
            int(self.get_parameter("height").value),
            float(self.get_parameter("maximum_depth_m").value),
            float(self.get_parameter("horizontal_fov_deg").value),
            float(self.get_parameter("vertical_fov_deg").value),
        )
        self._points = np.empty((0, 3), dtype=np.float32)
        self._person_ids = np.empty(0, dtype=np.int32)
        self._status = "WAITING FOR TOF DATA"
        self._detected = False
        self._nearest_m = float("nan")
        self._moving_zones = 0
        self._latest_image = None
        self._window = "ROS 2 ToF Human Motion Detection"
        self._gui_available = not any(
            "GUI:" in line and "NONE" in line
            for line in cv2.getBuildInformation().splitlines()
        )
        self._tk_root = None
        self._tk_label = None
        self._tk_photo = None
        if self._gui_available:
            cv2.namedWindow(self._window, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(
                self._window, self._renderer.width, self._renderer.height
            )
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

        self._cloud_subscription = self.create_subscription(
            PointCloud2,
            "/tof_motion/points",
            self._on_cloud,
            qos_profile_sensor_data,
        )
        self._status_subscription = self.create_subscription(
            String, "/tof_motion/status", self._on_status, 10
        )
        self._detected_subscription = self.create_subscription(
            Bool, "/tof_motion/detected", self._on_detected, 10
        )
        self._nearest_subscription = self.create_subscription(
            Float32,
            "/tof_motion/nearest_distance_m",
            self._on_nearest,
            10,
        )
        self._count_subscription = self.create_subscription(
            UInt16, "/tof_motion/moving_zone_count", self._on_count, 10
        )
        self._reset_client = self.create_client(
            Trigger, "/tof_motion/reset_background"
        )
        self._timer = self.create_timer(1.0 / 30.0, self._display)

    def _on_cloud(self, message: PointCloud2) -> None:
        self._points, self._person_ids = decode_person_cloud(message)

    def _on_status(self, message: String) -> None:
        self._status = message.data

    def _on_detected(self, message: Bool) -> None:
        self._detected = bool(message.data)

    def _on_nearest(self, message: Float32) -> None:
        self._nearest_m = float(message.data)

    def _on_count(self, message: UInt16) -> None:
        self._moving_zones = int(message.data)

    def _request_reset(self) -> None:
        if not self._reset_client.service_is_ready():
            self.get_logger().warning("Background reset service is not ready")
            return
        self._reset_client.call_async(Trigger.Request())

    def _save(self) -> None:
        if self._latest_image is None:
            return
        root = Path(str(self.get_parameter("project_root").value)).expanduser()
        target = Path(str(self.get_parameter("snapshot_dir").value)).expanduser()
        if not target.is_absolute():
            target = root / target
        target.mkdir(parents=True, exist_ok=True)
        path = target / (
            datetime.now().strftime("tof_motion_%Y%m%d_%H%M%S_%f") + ".png"
        )
        cv2.imwrite(str(path), self._latest_image)
        self.get_logger().info(f"Saved {path}")

    def _display(self) -> None:
        self._latest_image = self._renderer.render(
            self._points,
            self._person_ids,
            status=self._status,
            detected=self._detected,
            nearest_m=self._nearest_m,
            moving_zones=self._moving_zones,
        )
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
    node = ToFMotionViewerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

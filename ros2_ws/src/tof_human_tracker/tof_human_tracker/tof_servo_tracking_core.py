"""Person-centering and bounded yaw-control logic for an 8x8 ToF sensor."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import warnings

import numpy as np

from .tof_motion_core import cluster_motion_points, depth_grid_to_points, rotate_grid


class RobustScalarFilter:
    """Reject one-frame jumps with a rolling median, then apply an EMA."""

    def __init__(self, *, window_size: int = 3, alpha: float = 0.45) -> None:
        if window_size < 1:
            raise ValueError("window_size must be positive")
        if not 0.0 < alpha <= 1.0:
            raise ValueError("alpha must be in (0, 1]")
        self.window_size = int(window_size)
        self.alpha = float(alpha)
        self._values: deque[float] = deque(maxlen=self.window_size)
        self._filtered = float("nan")

    @property
    def value(self) -> float:
        return self._filtered

    def reset(self) -> None:
        self._values.clear()
        self._filtered = float("nan")

    def update(self, value: float) -> float:
        if not math.isfinite(value):
            self.reset()
            return self._filtered
        self._values.append(float(value))
        robust_value = float(np.median(np.asarray(self._values, dtype=np.float64)))
        if math.isfinite(self._filtered):
            self._filtered = (
                (1.0 - self.alpha) * self._filtered + self.alpha * robust_value
            )
        else:
            self._filtered = robust_value
        return self._filtered


@dataclass(frozen=True)
class PersonTrackingResult:
    distance_m: np.ndarray
    valid_mask: np.ndarray
    person_mask: np.ndarray
    calibrating: bool
    calibration_progress: float
    target_depth_m: float
    person_found: bool
    person_column: float
    person_centroid_xyz: np.ndarray
    horizontal_error_deg: float


class ToFPersonCenterTracker:
    """Follow the nearest person-sized ToF cluster towards the image centre."""

    def __init__(
        self,
        *,
        rows: int,
        columns: int,
        calibration_frames: int = 30,
        rotation_deg_ccw: int = 270,
        horizontal_fov_deg: float = 44.064190608084,
        vertical_fov_deg: float = 45.7153564227393,
        minimum_depth_m: float = 0.20,
        maximum_depth_m: float = 2.0,
        depth_gate_m: float = 0.75,
        minimum_person_zones: int = 2,
        cluster_distance_m: float = 0.30,
        target_depth_alpha: float = 0.03,
        background_frames: int = 0,
        background_threshold_m: float = 0.20,
        ignored_bottom_rows: int = 0,
        minimum_person_rows: int = 1,
        minimum_detection_frames: int = 1,
    ) -> None:
        if rows <= 0 or columns <= 0:
            raise ValueError("rows and columns must be positive")
        if calibration_frames < 0:
            raise ValueError("calibration_frames cannot be negative")
        if not 0.0 < minimum_depth_m < maximum_depth_m:
            raise ValueError("depth limits must satisfy 0 < minimum < maximum")
        if depth_gate_m <= 0.0:
            raise ValueError("depth_gate_m must be positive")
        if minimum_person_zones < 1:
            raise ValueError("minimum_person_zones must be positive")
        if cluster_distance_m <= 0.0:
            raise ValueError("cluster_distance_m must be positive")
        if not 0.0 <= target_depth_alpha <= 1.0:
            raise ValueError("target_depth_alpha must be between zero and one")
        if background_frames < 0:
            raise ValueError("background_frames cannot be negative")
        if background_threshold_m <= 0.0:
            raise ValueError("background_threshold_m must be positive")
        if ignored_bottom_rows < 0:
            raise ValueError("ignored_bottom_rows cannot be negative")
        if minimum_person_rows < 1:
            raise ValueError("minimum_person_rows must be positive")
        if minimum_detection_frames < 1:
            raise ValueError("minimum_detection_frames must be positive")
        if rotation_deg_ccw in {90, 270}:
            self.output_shape = (columns, rows)
        elif rotation_deg_ccw in {0, 180}:
            self.output_shape = (rows, columns)
        else:
            raise ValueError("rotation_deg_ccw must be 0, 90, 180, or 270")

        self.input_shape = (rows, columns)
        self.calibration_frames = calibration_frames
        self.rotation_deg_ccw = rotation_deg_ccw
        self.horizontal_fov_deg = horizontal_fov_deg
        self.vertical_fov_deg = vertical_fov_deg
        self.minimum_depth_m = minimum_depth_m
        self.maximum_depth_m = maximum_depth_m
        self.depth_gate_m = depth_gate_m
        self.minimum_person_zones = minimum_person_zones
        self.cluster_distance_m = cluster_distance_m
        self.target_depth_alpha = target_depth_alpha
        self.background_frames = background_frames
        self.background_threshold_m = background_threshold_m
        self.ignored_bottom_rows = ignored_bottom_rows
        self.minimum_person_rows = minimum_person_rows
        self.minimum_detection_frames = minimum_detection_frames
        self._calibration_depths: list[float] = []
        self._background_samples: list[np.ndarray] = []
        self._background_depth = np.full(self.output_shape, np.nan, np.float32)
        self._background_ready = background_frames == 0
        self._target_depth_m = float("nan")
        self._last_person_column = (self.output_shape[1] - 1) * 0.5
        self._last_person_centroid_xyz = np.full(3, np.nan, dtype=np.float32)
        self._detection_streak = 0

    @property
    def calibrated(self) -> bool:
        return self.calibration_frames == 0 or math.isfinite(self._target_depth_m)

    @property
    def target_depth_m(self) -> float:
        return self._target_depth_m

    @property
    def background_ready(self) -> bool:
        return self._background_ready

    def reset(self) -> None:
        self._calibration_depths.clear()
        self._background_samples.clear()
        self._background_depth[:] = np.nan
        self._background_ready = self.background_frames == 0
        self._target_depth_m = float("nan")
        self._last_person_column = (self.output_shape[1] - 1) * 0.5
        self._last_person_centroid_xyz[:] = np.nan
        self._detection_streak = 0

    def _prepare(self, distance_mm: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        raw = np.asarray(distance_mm, dtype=np.float32)
        if raw.shape != self.input_shape:
            raise ValueError(
                f"expected input shape {self.input_shape}, received {raw.shape}"
            )
        depth = rotate_grid(raw, self.rotation_deg_ccw) * 0.001
        valid = (
            np.isfinite(depth)
            & (depth >= self.minimum_depth_m)
            & (depth <= self.maximum_depth_m)
        )
        depth = depth.astype(np.float32, copy=True)
        depth[~valid] = np.nan
        return depth, valid

    def _calibration_sample(self, depth: np.ndarray, valid: np.ndarray) -> float:
        rows, columns = depth.shape
        centre = (columns - 1) * 0.5
        column_indices = np.arange(columns)
        centre_columns = np.abs(column_indices - centre) <= 1.0
        row_margin = 1 if rows >= 5 else 0
        roi = np.zeros(depth.shape, dtype=bool)
        roi[row_margin : rows - row_margin if row_margin else rows, centre_columns] = True
        values = depth[roi & valid]
        if len(values) < self.minimum_person_zones:
            return float("nan")
        # Favour the nearer torso/head returns while rejecting a single near outlier.
        return float(np.percentile(values, 40.0))

    def _result(
        self,
        depth: np.ndarray,
        valid: np.ndarray,
        person_mask: np.ndarray,
        *,
        calibrating: bool,
        progress: float,
        person_found: bool,
        person_column: float = float("nan"),
        person_centroid_xyz: np.ndarray | None = None,
        horizontal_error_deg: float = float("nan"),
    ) -> PersonTrackingResult:
        return PersonTrackingResult(
            distance_m=depth,
            valid_mask=valid,
            person_mask=person_mask,
            calibrating=calibrating,
            calibration_progress=float(np.clip(progress, 0.0, 1.0)),
            target_depth_m=self._target_depth_m,
            person_found=person_found,
            person_column=person_column,
            person_centroid_xyz=(
                np.full(3, np.nan, dtype=np.float32)
                if person_centroid_xyz is None
                else np.asarray(person_centroid_xyz, dtype=np.float32).reshape(3)
            ),
            horizontal_error_deg=horizontal_error_deg,
        )

    def process(self, distance_mm: np.ndarray) -> PersonTrackingResult:
        depth, valid = self._prepare(distance_mm)
        empty = np.zeros(depth.shape, dtype=bool)

        if not self._background_ready:
            self._background_samples.append(depth.copy())
            progress = len(self._background_samples) / self.background_frames
            if len(self._background_samples) >= self.background_frames:
                with warnings.catch_warnings():
                    warnings.simplefilter("ignore", category=RuntimeWarning)
                    self._background_depth = np.nanmedian(
                        np.stack(self._background_samples), axis=0
                    ).astype(np.float32)
                self._background_samples.clear()
                self._background_ready = True
                progress = 1.0
            return self._result(
                np.full_like(depth, np.nan),
                np.zeros_like(valid),
                empty,
                calibrating=not self._background_ready,
                progress=progress,
                person_found=False,
            )

        if self.calibration_frames > 0 and not self.calibrated:
            sample = self._calibration_sample(depth, valid)
            if math.isfinite(sample):
                self._calibration_depths.append(sample)
            progress = len(self._calibration_depths) / self.calibration_frames
            if len(self._calibration_depths) >= self.calibration_frames:
                self._target_depth_m = float(np.median(self._calibration_depths))
                self._calibration_depths.clear()
                progress = 1.0
            return self._result(
                depth,
                valid,
                empty,
                calibrating=not self.calibrated,
                progress=progress,
                person_found=False,
            )

        automatic_target = self.calibration_frames == 0
        candidates = (
            valid
            if automatic_target
            else valid & (np.abs(depth - self._target_depth_m) <= self.depth_gate_m)
        )
        if self.background_frames > 0:
            background_valid = np.isfinite(self._background_depth)
            closer_than_background = (
                self._background_depth - depth
            ) >= self.background_threshold_m
            candidates &= ~background_valid | closer_than_background
        if self.ignored_bottom_rows > 0:
            rows_to_ignore = min(self.ignored_bottom_rows, candidates.shape[0])
            candidates[-rows_to_ignore:, :] = False
        points = depth_grid_to_points(
            depth, self.horizontal_fov_deg, self.vertical_fov_deg
        )
        labels, centroids = cluster_motion_points(
            points,
            candidates,
            self.minimum_person_zones,
            self.cluster_distance_m,
        )
        if len(centroids) and self.minimum_person_rows > 1:
            filtered_labels = np.zeros_like(labels)
            filtered_centroids = []
            next_label = 1
            for old_label in range(1, len(centroids) + 1):
                cells = np.argwhere(labels == old_label)
                row_span = int(np.ptp(cells[:, 0])) + 1 if len(cells) else 0
                if row_span < self.minimum_person_rows:
                    continue
                filtered_labels[labels == old_label] = next_label
                filtered_centroids.append(centroids[old_label - 1])
                next_label += 1
            labels = filtered_labels
            centroids = (
                np.asarray(filtered_centroids, dtype=np.float32).reshape(-1, 3)
                if filtered_centroids
                else np.empty((0, 3), dtype=np.float32)
            )
        # Publish and display only coherent 3-D clusters. Isolated valid ToF
        # returns are common background/sensor noise and must not pull the
        # target line or clutter the operator view.
        clustered_valid = valid & (labels > 0)
        clustered_depth = depth.copy()
        clustered_depth[~clustered_valid] = np.nan
        if not len(centroids):
            self._detection_streak = 0
            return self._result(
                clustered_depth,
                clustered_valid,
                empty,
                calibrating=False,
                progress=1.0,
                person_found=False,
            )

        centre_column = (depth.shape[1] - 1) * 0.5
        scored_clusters = []
        for label in range(1, len(centroids) + 1):
            mask = labels == label
            cells = np.argwhere(mask)
            median_depth = float(np.nanmedian(depth[mask]))
            column = float(np.mean(cells[:, 1]))
            cluster_centroid_xyz = np.nanmedian(points[mask], axis=0)
            continuity_score = abs(column - self._last_person_column) / max(
                1.0, depth.shape[1] - 1
            )
            centre_score = abs(column - centre_column) / max(1.0, depth.shape[1] - 1)
            if automatic_target:
                if np.all(np.isfinite(self._last_person_centroid_xyz)):
                    spatial_jump_m = float(
                        np.linalg.norm(
                            cluster_centroid_xyz - self._last_person_centroid_xyz
                        )
                    )
                    # Prefer a near target while using 3-D continuity as a tie-breaker.
                    # The old continuity-dominant score could remain attached to a
                    # right-side room return after the person had moved to the left.
                    score = (
                        median_depth
                        + 0.75 * spatial_jump_m
                        + 0.05 * continuity_score
                    )
                else:
                    # Initial acquisition in the intended clear room uses the nearest
                    # coherent cluster, with a small preference for the image centre.
                    score = median_depth + 0.05 * centre_score
            else:
                depth_score = (
                    abs(median_depth - self._target_depth_m) / self.depth_gate_m
                )
                score = depth_score + 0.45 * continuity_score + 0.10 * centre_score
            scored_clusters.append(
                (score, label, median_depth, column, cluster_centroid_xyz)
            )

        (
            _score,
            selected_label,
            median_depth,
            person_column,
            person_centroid_xyz,
        ) = min(scored_clusters, key=lambda item: item[0])
        person_mask = labels == selected_label
        previous_centroid = self._last_person_centroid_xyz.copy()
        if np.all(np.isfinite(previous_centroid)):
            confirmation_jump_m = float(
                np.linalg.norm(person_centroid_xyz - previous_centroid)
            )
            if confirmation_jump_m <= max(0.60, 2.0 * self.cluster_distance_m):
                self._detection_streak += 1
            else:
                self._detection_streak = 1
        else:
            self._detection_streak = 1
        self._last_person_column = person_column
        self._last_person_centroid_xyz = person_centroid_xyz.astype(
            np.float32, copy=True
        )
        if self._detection_streak < self.minimum_detection_frames:
            return self._result(
                clustered_depth,
                clustered_valid,
                empty,
                calibrating=False,
                progress=1.0,
                person_found=False,
            )
        alpha = self.target_depth_alpha
        if automatic_target and not math.isfinite(self._target_depth_m):
            self._target_depth_m = median_depth
        else:
            self._target_depth_m = (
                (1.0 - alpha) * self._target_depth_m + alpha * median_depth
            )
        horizontal_error_deg = (
            (person_column + 0.5) / depth.shape[1] - 0.5
        ) * self.horizontal_fov_deg
        return self._result(
            clustered_depth,
            clustered_valid,
            person_mask,
            calibrating=False,
            progress=1.0,
            person_found=True,
            person_column=person_column,
            person_centroid_xyz=person_centroid_xyz,
            horizontal_error_deg=horizontal_error_deg,
        )


def bearing_from_fixed_tof_deg(
    person_centroid_xyz: np.ndarray,
    *,
    servo_offset_x_m: float = 0.0,
    servo_offset_z_m: float = 0.0,
    yaw_offset_deg: float = 0.0,
    left_yaw_scale: float = 1.0,
    right_yaw_scale: float = 1.0,
) -> float:
    """Calculate servo yaw from a person position measured by a fixed ToF.

    ToF coordinates use +x to the displayed right and +z forward. The servo
    offsets describe the servo pivot in that same ToF coordinate system. A
    positive returned angle points the support towards the displayed right.
    """
    centroid = np.asarray(person_centroid_xyz, dtype=np.float64).reshape(3)
    if left_yaw_scale <= 0.0 or right_yaw_scale <= 0.0:
        raise ValueError("left_yaw_scale and right_yaw_scale must be positive")
    if not np.all(np.isfinite(centroid)):
        return float("nan")
    relative_x = float(centroid[0]) - float(servo_offset_x_m)
    relative_z = float(centroid[2]) - float(servo_offset_z_m)
    if relative_z <= 0.0 and abs(relative_x) < 1e-9:
        return float("nan")
    bearing = math.degrees(math.atan2(relative_x, relative_z))
    bearing *= left_yaw_scale if bearing < 0.0 else right_yaw_scale
    return bearing + float(yaw_offset_deg)


@dataclass(frozen=True)
class AbsoluteYawControlResult:
    target_yaw_deg: float
    desired_yaw_deg: float
    step_deg: float
    on_target: bool
    at_limit: bool


class AbsoluteBearingYawController:
    """Rate-limit an absolute fixed-ToF bearing into a bounded servo command."""

    def __init__(
        self,
        *,
        maximum_step_deg: float = 0.8,
        maximum_yaw_deg: float = 45.0,
        deadband_deg: float = 1.0,
    ) -> None:
        if maximum_step_deg <= 0.0:
            raise ValueError("maximum_step_deg must be positive")
        if maximum_yaw_deg <= 0.0:
            raise ValueError("maximum_yaw_deg must be positive")
        if deadband_deg < 0.0:
            raise ValueError("deadband_deg cannot be negative")
        self.maximum_step_deg = maximum_step_deg
        self.maximum_yaw_deg = maximum_yaw_deg
        self.deadband_deg = deadband_deg
        self._target_yaw_deg = 0.0

    @property
    def target_yaw_deg(self) -> float:
        return self._target_yaw_deg

    def reset(self) -> None:
        self._target_yaw_deg = 0.0

    def update(
        self, desired_yaw_deg: float, person_found: bool
    ) -> AbsoluteYawControlResult:
        if not person_found or not math.isfinite(desired_yaw_deg):
            return AbsoluteYawControlResult(
                self._target_yaw_deg,
                float("nan"),
                0.0,
                False,
                False,
            )
        bounded_desired = float(
            np.clip(desired_yaw_deg, -self.maximum_yaw_deg, self.maximum_yaw_deg)
        )
        at_limit = not math.isclose(
            bounded_desired, desired_yaw_deg, abs_tol=1e-6
        )
        remaining = bounded_desired - self._target_yaw_deg
        if abs(remaining) <= self.deadband_deg:
            return AbsoluteYawControlResult(
                self._target_yaw_deg,
                bounded_desired,
                0.0,
                True,
                at_limit,
            )
        step = float(
            np.clip(remaining, -self.maximum_step_deg, self.maximum_step_deg)
        )
        self._target_yaw_deg += step
        return AbsoluteYawControlResult(
            self._target_yaw_deg,
            bounded_desired,
            step,
            False,
            at_limit,
        )


@dataclass(frozen=True)
class YawControlResult:
    target_yaw_deg: float
    step_deg: float
    centred: bool
    at_limit: bool


class BoundedYawController:
    """Incremental P controller with a dead band, step limit and travel limit."""

    def __init__(
        self,
        *,
        gain: float = 0.45,
        deadband_deg: float = 4.0,
        maximum_step_deg: float = 2.0,
        maximum_yaw_deg: float = 45.0,
    ) -> None:
        if gain <= 0.0:
            raise ValueError("gain must be positive")
        if deadband_deg < 0.0:
            raise ValueError("deadband_deg cannot be negative")
        if maximum_step_deg <= 0.0:
            raise ValueError("maximum_step_deg must be positive")
        if maximum_yaw_deg <= 0.0:
            raise ValueError("maximum_yaw_deg must be positive")
        self.gain = gain
        self.deadband_deg = deadband_deg
        self.maximum_step_deg = maximum_step_deg
        self.maximum_yaw_deg = maximum_yaw_deg
        self._target_yaw_deg = 0.0

    @property
    def target_yaw_deg(self) -> float:
        return self._target_yaw_deg

    def reset(self) -> None:
        self._target_yaw_deg = 0.0

    def update(self, horizontal_error_deg: float, person_found: bool) -> YawControlResult:
        if not person_found or not math.isfinite(horizontal_error_deg):
            return YawControlResult(self._target_yaw_deg, 0.0, False, False)
        if abs(horizontal_error_deg) <= self.deadband_deg:
            return YawControlResult(self._target_yaw_deg, 0.0, True, False)

        effective_error = math.copysign(
            abs(horizontal_error_deg) - self.deadband_deg,
            horizontal_error_deg,
        )
        requested_step = self.gain * effective_error
        step = float(
            np.clip(requested_step, -self.maximum_step_deg, self.maximum_step_deg)
        )
        unclipped = self._target_yaw_deg + step
        updated = float(np.clip(unclipped, -self.maximum_yaw_deg, self.maximum_yaw_deg))
        actual_step = updated - self._target_yaw_deg
        self._target_yaw_deg = updated
        return YawControlResult(
            target_yaw_deg=updated,
            step_deg=actual_step,
            centred=False,
            at_limit=not math.isclose(updated, unclipped, abs_tol=1e-6),
        )

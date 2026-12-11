"""ToF-only background subtraction and sparse 3-D point generation."""

from __future__ import annotations

from dataclasses import dataclass
import math
import warnings

import numpy as np


@dataclass(frozen=True)
class MotionResult:
    """One processed ToF frame in the rotated, display-facing orientation."""

    distance_m: np.ndarray
    points_xyz: np.ndarray
    valid_mask: np.ndarray
    candidate_mask: np.ndarray
    moving_mask: np.ndarray
    person_labels: np.ndarray
    person_centroids_xyz: np.ndarray
    calibrating: bool
    calibration_progress: float
    detected: bool
    moving_zone_count: int
    person_count: int
    nearest_motion_m: float


def rotate_grid(values: np.ndarray, rotation_deg_ccw: int) -> np.ndarray:
    """Rotate a two-dimensional sensor grid counter-clockwise."""
    if rotation_deg_ccw not in {0, 90, 180, 270}:
        raise ValueError("rotation_deg_ccw must be 0, 90, 180, or 270")
    return np.rot90(np.asarray(values), k=rotation_deg_ccw // 90)


def depth_grid_to_points(
    distance_m: np.ndarray,
    horizontal_fov_deg: float,
    vertical_fov_deg: float,
) -> np.ndarray:
    """Convert radial zone distances to sensor-centred XYZ points.

    Coordinates use +x to the displayed right, +y up and +z forward. Each zone
    is represented by its centre ray. Invalid input distances produce NaN points.
    """
    depth = np.asarray(distance_m, dtype=np.float32)
    if depth.ndim != 2 or min(depth.shape) <= 0:
        raise ValueError("distance_m must be a non-empty two-dimensional array")
    if not 0.0 < horizontal_fov_deg < 180.0:
        raise ValueError("horizontal_fov_deg must be between 0 and 180")
    if not 0.0 < vertical_fov_deg < 180.0:
        raise ValueError("vertical_fov_deg must be between 0 and 180")

    rows, columns = depth.shape
    horizontal = (
        (np.arange(columns, dtype=np.float32) + 0.5) / columns - 0.5
    ) * math.radians(horizontal_fov_deg)
    vertical = (
        0.5 - (np.arange(rows, dtype=np.float32) + 0.5) / rows
    ) * math.radians(vertical_fov_deg)
    angle_x, angle_y = np.meshgrid(horizontal, vertical)
    rays = np.stack(
        (np.tan(angle_x), np.tan(angle_y), np.ones_like(angle_x)), axis=-1
    )
    rays /= np.linalg.norm(rays, axis=-1, keepdims=True)
    points = rays * depth[..., None]
    valid = np.isfinite(depth) & (depth > 0.0)
    points[~valid] = np.nan
    return points.astype(np.float32)


def cluster_motion_points(
    points_xyz: np.ndarray,
    candidate_mask: np.ndarray,
    minimum_size: int,
    maximum_link_distance_m: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Cluster candidate zones by 3-D proximity.

    This intentionally uses XYZ distance rather than only 2-D grid adjacency. A near
    person and a far person can therefore remain separate even when their zones touch in
    the 8×8 image. Clusters are connected transitively through links no longer than the
    configured distance.
    """
    points = np.asarray(points_xyz, dtype=np.float32)
    candidates = np.asarray(candidate_mask, dtype=bool)
    if points.shape != (*candidates.shape, 3):
        raise ValueError("points_xyz and candidate_mask shapes do not match")
    if minimum_size < 1:
        raise ValueError("minimum_size must be at least one")
    if maximum_link_distance_m <= 0.0:
        raise ValueError("maximum_link_distance_m must be positive")

    cells = np.argwhere(candidates)
    if not len(cells):
        return np.zeros(candidates.shape, dtype=np.int32), np.empty((0, 3), np.float32)
    values = points[cells[:, 0], cells[:, 1]]
    finite = np.all(np.isfinite(values), axis=1)
    cells = cells[finite]
    values = values[finite]
    labels = np.zeros(candidates.shape, dtype=np.int32)
    if not len(cells):
        return labels, np.empty((0, 3), np.float32)

    distances = np.linalg.norm(values[:, None, :] - values[None, :, :], axis=-1)
    neighbours = distances <= maximum_link_distance_m
    visited = np.zeros(len(cells), dtype=bool)
    accepted: list[tuple[np.ndarray, np.ndarray]] = []
    for start in range(len(cells)):
        if visited[start]:
            continue
        stack = [start]
        visited[start] = True
        members = []
        while stack:
            current = stack.pop()
            members.append(current)
            for neighbour in np.flatnonzero(neighbours[current]):
                if not visited[neighbour]:
                    visited[neighbour] = True
                    stack.append(int(neighbour))
        if len(members) >= minimum_size:
            indices = np.asarray(members, dtype=np.int32)
            accepted.append((cells[indices], values[indices]))

    accepted.sort(key=lambda item: float(np.mean(np.linalg.norm(item[1], axis=1))))
    centroids = []
    for label, (cluster_cells, cluster_points) in enumerate(accepted, start=1):
        labels[cluster_cells[:, 0], cluster_cells[:, 1]] = label
        centroids.append(np.mean(cluster_points, axis=0))
    return labels, (
        np.asarray(centroids, dtype=np.float32).reshape(-1, 3)
        if centroids
        else np.empty((0, 3), dtype=np.float32)
    )


class PersonTracker:
    """Assign stable integer IDs to short-lived 3-D centroid observations."""

    def __init__(self, maximum_match_distance_m: float = 0.9, maximum_missed_frames: int = 5):
        if maximum_match_distance_m <= 0.0:
            raise ValueError("maximum_match_distance_m must be positive")
        if maximum_missed_frames < 0:
            raise ValueError("maximum_missed_frames cannot be negative")
        self.maximum_match_distance_m = maximum_match_distance_m
        self.maximum_missed_frames = maximum_missed_frames
        self._tracks: dict[int, tuple[np.ndarray, int]] = {}
        self._next_id = 1

    def reset(self) -> None:
        self._tracks.clear()
        self._next_id = 1

    def update(self, centroids_xyz: np.ndarray) -> np.ndarray:
        observations = np.asarray(centroids_xyz, dtype=np.float32).reshape(-1, 3)
        aged = {
            track_id: (centroid, missed + 1)
            for track_id, (centroid, missed) in self._tracks.items()
        }
        assigned_ids = np.zeros(len(observations), dtype=np.int32)
        if aged and len(observations):
            candidates = []
            for track_id, (centroid, _missed) in aged.items():
                for observation_index, observation in enumerate(observations):
                    distance = float(np.linalg.norm(centroid - observation))
                    if distance <= self.maximum_match_distance_m:
                        candidates.append((distance, track_id, observation_index))
            used_tracks = set()
            used_observations = set()
            for _distance, track_id, observation_index in sorted(candidates):
                if track_id in used_tracks or observation_index in used_observations:
                    continue
                assigned_ids[observation_index] = track_id
                aged[track_id] = (observations[observation_index].copy(), 0)
                used_tracks.add(track_id)
                used_observations.add(observation_index)

        for observation_index in np.flatnonzero(assigned_ids == 0):
            track_id = self._next_id
            self._next_id += 1
            assigned_ids[observation_index] = track_id
            aged[track_id] = (observations[observation_index].copy(), 0)
        self._tracks = {
            track_id: (centroid, missed)
            for track_id, (centroid, missed) in aged.items()
            if missed <= self.maximum_missed_frames
        }
        return assigned_ids


def compact_track_ids(track_ids: np.ndarray) -> np.ndarray:
    """Map currently visible internal track IDs to the public range 1..N."""
    internal = np.asarray(track_ids, dtype=np.int32).reshape(-1)
    visible = sorted(int(value) for value in np.unique(internal) if value > 0)
    mapping = {track_id: display_id for display_id, track_id in enumerate(visible, 1)}
    return np.asarray([mapping.get(int(value), 0) for value in internal], dtype=np.int32)


class ToFMotionDetector:
    """Learn an empty-room background and detect closer connected regions."""

    def __init__(
        self,
        *,
        rows: int,
        columns: int,
        calibration_frames: int = 30,
        rotation_deg_ccw: int = 270,
        horizontal_fov_deg: float = 44.064190608084,
        vertical_fov_deg: float = 45.7153564227393,
        minimum_depth_m: float = 0.15,
        maximum_depth_m: float = 4.0,
        motion_threshold_m: float = 0.20,
        minimum_moving_zones: int = 2,
        person_cluster_distance_m: float = 0.30,
        persistence_frames: int = 2,
        background_alpha: float = 0.005,
        detect_new_valid_zones: bool = True,
    ) -> None:
        if rows <= 0 or columns <= 0:
            raise ValueError("rows and columns must be positive")
        if calibration_frames < 1:
            raise ValueError("calibration_frames must be at least one")
        if not 0.0 < minimum_depth_m < maximum_depth_m:
            raise ValueError("depth limits must satisfy 0 < minimum < maximum")
        if motion_threshold_m <= 0.0:
            raise ValueError("motion_threshold_m must be positive")
        if minimum_moving_zones < 1:
            raise ValueError("minimum_moving_zones must be at least one")
        if person_cluster_distance_m <= 0.0:
            raise ValueError("person_cluster_distance_m must be positive")
        if persistence_frames < 1:
            raise ValueError("persistence_frames must be at least one")
        if not 0.0 <= background_alpha <= 1.0:
            raise ValueError("background_alpha must be between zero and one")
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
        self.motion_threshold_m = motion_threshold_m
        self.minimum_moving_zones = minimum_moving_zones
        self.person_cluster_distance_m = person_cluster_distance_m
        self.persistence_frames = persistence_frames
        self.background_alpha = background_alpha
        self.detect_new_valid_zones = detect_new_valid_zones
        self._calibration: list[np.ndarray] = []
        self._background_m: np.ndarray | None = None
        self._motion_streak = 0

    @property
    def background_m(self) -> np.ndarray | None:
        if self._background_m is None:
            return None
        return self._background_m.copy()

    def reset(self) -> None:
        self._calibration.clear()
        self._background_m = None
        self._motion_streak = 0

    def _prepare_depth(self, distance_mm: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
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

    def _result(
        self,
        depth: np.ndarray,
        valid: np.ndarray,
        moving: np.ndarray,
        candidate_mask: np.ndarray | None = None,
        person_labels: np.ndarray | None = None,
        person_centroids_xyz: np.ndarray | None = None,
        *,
        calibrating: bool,
        progress: float,
        detected: bool,
    ) -> MotionResult:
        points = depth_grid_to_points(
            depth, self.horizontal_fov_deg, self.vertical_fov_deg
        )
        if person_labels is None:
            person_labels = np.zeros(depth.shape, dtype=np.int32)
        if candidate_mask is None:
            candidate_mask = np.zeros(depth.shape, dtype=bool)
        if person_centroids_xyz is None:
            person_centroids_xyz = np.empty((0, 3), dtype=np.float32)
        moving_count = int(np.count_nonzero(moving))
        nearest = (
            float(np.nanmin(depth[moving])) if moving_count else float("nan")
        )
        return MotionResult(
            distance_m=depth,
            points_xyz=points,
            valid_mask=valid,
            candidate_mask=candidate_mask,
            moving_mask=moving,
            person_labels=person_labels,
            person_centroids_xyz=person_centroids_xyz,
            calibrating=calibrating,
            calibration_progress=float(np.clip(progress, 0.0, 1.0)),
            detected=detected,
            moving_zone_count=moving_count,
            person_count=len(person_centroids_xyz),
            nearest_motion_m=nearest,
        )

    def process(self, distance_mm: np.ndarray) -> MotionResult:
        depth, valid = self._prepare_depth(distance_mm)
        empty_motion = np.zeros(self.output_shape, dtype=bool)

        if self._background_m is None:
            self._calibration.append(depth.copy())
            progress = len(self._calibration) / self.calibration_frames
            if len(self._calibration) >= self.calibration_frames:
                stack = np.stack(self._calibration, axis=0)
                with warnings.catch_warnings():
                    warnings.simplefilter("ignore", category=RuntimeWarning)
                    self._background_m = np.nanmedian(stack, axis=0).astype(np.float32)
                self._calibration.clear()
                progress = 1.0
            return self._result(
                depth,
                valid,
                empty_motion,
                calibrating=self._background_m is None,
                progress=progress,
                detected=False,
            )

        background_valid = np.isfinite(self._background_m)
        closer = (
            valid
            & background_valid
            & ((self._background_m - depth) >= self.motion_threshold_m)
        )
        if self.detect_new_valid_zones:
            closer |= valid & ~background_valid
        points = depth_grid_to_points(
            depth, self.horizontal_fov_deg, self.vertical_fov_deg
        )
        person_labels, centroids = cluster_motion_points(
            points,
            closer,
            self.minimum_moving_zones,
            self.person_cluster_distance_m,
        )
        moving = person_labels > 0

        if np.any(moving):
            self._motion_streak += 1
        else:
            self._motion_streak = 0
        detected = self._motion_streak >= self.persistence_frames

        stable = valid & background_valid & ~closer
        if self.background_alpha > 0.0 and np.any(stable):
            alpha = self.background_alpha
            self._background_m[stable] = (
                (1.0 - alpha) * self._background_m[stable] + alpha * depth[stable]
            )

        return self._result(
            depth,
            valid,
            moving,
            closer,
            person_labels,
            centroids,
            calibrating=False,
            progress=1.0,
            detected=detected,
        )

#!/usr/bin/env python3
"""Read one VL53L5CX grid from CSV-mm or a printed 8x8 matrix stream."""

from __future__ import annotations

import argparse
import csv
import math
import re
import struct
import sys
import zlib
from dataclasses import dataclass
from pathlib import Path

import numpy as np


INVALID_TOKENS = {"", "--", "nan", "+nan", "-nan", "invalid", "none", "null"}
MATRIX_HEADER_RE = re.compile(r"distance\s+matrix\s*\(\s*(cm|mm)\s*\)", re.IGNORECASE)
MATRIX_ROW_RE = re.compile(r"^\s*R([0-7])\s*\|\s*(.*?)\s*$", re.IGNORECASE)
V2_HEADER_RE = re.compile(r"^\s*TOF_FRAME_V2,(\d+),(-?\d+),(\d+)\s*$")
V3_HEADER_RE = re.compile(r"^\s*TOF_FRAME_V3,(\d+),(-?\d+),(\d+)\s*$")
V2_END = "TOF_FRAME_END"
V2_VALID_STATUSES = {5, 6, 9}
BINARY_MAGIC = b"TOF4"
BINARY_VERSION = 1
BINARY_HEADER = struct.Struct("<4sBBBBBbH")
BINARY_TARGET = struct.Struct("<BhHIB")


@dataclass
class ToFFrame:
    """One parsed frame plus optional sensor-native per-zone quality signals."""

    distance_mm: np.ndarray
    raw_distance_mm: np.ndarray
    status: np.ndarray | None = None
    sigma_mm: np.ndarray | None = None
    signal_kcps_spad: np.ndarray | None = None
    reflectance_percent: np.ndarray | None = None
    ambient_kcps_spad: np.ndarray | None = None
    target_count: np.ndarray | None = None
    stream_count: int | None = None
    sensor_temperature_c: int | None = None
    targets_per_zone: int = 1
    source_format: str = "legacy"
    target_distance_mm: np.ndarray | None = None
    target_status_all: np.ndarray | None = None
    target_sigma_mm: np.ndarray | None = None
    target_signal_kcps_spad: np.ndarray | None = None
    target_reflectance_percent: np.ndarray | None = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--out", default="examples/real_case/tof_mm.csv")
    parser.add_argument(
        "--quality-out",
        default=None,
        help="Optional .npz path for TOF_FRAME_V2/V3 native quality arrays",
    )
    parser.add_argument("--timeout", type=float, default=2.0, help="Serial read timeout in seconds")
    return parser.parse_args()


def parse_value(token: str) -> float:
    """Parse one sensor value, returning NaN for invalid/non-positive tokens."""
    normalized = token.strip().lower()
    if normalized in INVALID_TOKENS or (normalized and set(normalized) == {"-"}):
        return float("nan")
    try:
        value = float(normalized)
    except ValueError as error:
        raise ValueError(f"invalid token {token!r}") from error
    return value if math.isfinite(value) and value > 0 else float("nan")


def parse_line(line: str) -> np.ndarray:
    """Parse a single CSV line containing 16 or 64 millimeter values."""
    tokens = [token.strip() for token in line.strip().split(",")]
    if len(tokens) not in (16, 64):
        raise ValueError(f"expected 16 or 64 values, received {len(tokens)}")
    values = [parse_value(token) for token in tokens]
    side = 4 if len(values) == 16 else 8
    return np.asarray(values, dtype=np.float32).reshape(side, side)


class ToFStreamParser:
    """Accumulate either a one-line CSV frame or an 8-row printed table frame."""

    def __init__(self) -> None:
        self._matrix_unit: str | None = None
        self._matrix_rows: dict[int, list[float]] = {}
        self._v2_header: tuple[int, int, int] | None = None
        self._v2_zones: dict[int, tuple[int, int, int, int, int, int, int]] = {}
        self._v3_header: tuple[int, int, int] | None = None
        self._v3_zones: dict[int, tuple[int, int, tuple[int, ...]]] = {}
        self.last_format = "unknown"
        self.last_frame: ToFFrame | None = None
        self._byte_buffer = bytearray()
        self._text_buffer = ""

    def _reset_v2(self) -> None:
        self._v2_header = None
        self._v2_zones.clear()

    def _reset_v3(self) -> None:
        self._v3_header = None
        self._v3_zones.clear()

    def _finish_v2(self) -> np.ndarray | None:
        if self._v2_header is None or set(self._v2_zones) != set(range(64)):
            self._reset_v2()
            return None
        stream_count, temperature_c, targets_per_zone = self._v2_header
        if targets_per_zone != 1:
            self._reset_v2()
            return None

        raw_distance = np.full((8, 8), np.nan, dtype=np.float32)
        filtered_distance = np.full((8, 8), np.nan, dtype=np.float32)
        target_count = np.zeros((8, 8), dtype=np.uint8)
        status = np.full((8, 8), 255, dtype=np.uint8)
        sigma = np.full((8, 8), np.nan, dtype=np.float32)
        signal = np.full((8, 8), np.nan, dtype=np.float32)
        reflectance = np.full((8, 8), np.nan, dtype=np.float32)
        ambient = np.full((8, 8), np.nan, dtype=np.float32)
        for zone, values in self._v2_zones.items():
            count, zone_status, distance, zone_sigma, zone_signal, zone_reflectance, zone_ambient = values
            row, col = divmod(zone, 8)
            target_count[row, col] = count
            status[row, col] = zone_status
            if distance > 0:
                raw_distance[row, col] = distance
            if count > 0 and zone_status in V2_VALID_STATUSES and distance > 0:
                filtered_distance[row, col] = distance
            if zone_sigma >= 0:
                sigma[row, col] = zone_sigma
            if zone_signal >= 0:
                signal[row, col] = zone_signal
            if zone_reflectance >= 0:
                reflectance[row, col] = zone_reflectance
            if zone_ambient >= 0:
                ambient[row, col] = zone_ambient

        self.last_frame = ToFFrame(
            distance_mm=filtered_distance,
            raw_distance_mm=raw_distance,
            status=status,
            sigma_mm=sigma,
            signal_kcps_spad=signal,
            reflectance_percent=reflectance,
            ambient_kcps_spad=ambient,
            target_count=target_count,
            stream_count=stream_count,
            sensor_temperature_c=temperature_c,
            targets_per_zone=targets_per_zone,
            source_format="TOF_FRAME_V2",
        )
        self.last_format = "TOF_FRAME_V2 quality frame (mm)"
        self._reset_v2()
        return filtered_distance

    def _finish_v3(self) -> np.ndarray | None:
        if self._v3_header is None or set(self._v3_zones) != set(range(64)):
            self._reset_v3()
            return None
        stream_count, temperature_c, targets_per_zone = self._v3_header
        if not 1 <= targets_per_zone <= 4:
            self._reset_v3()
            return None

        target_shape = (8, 8, targets_per_zone)
        target_distance = np.full(target_shape, np.nan, dtype=np.float32)
        target_status = np.full(target_shape, 255, dtype=np.uint8)
        target_sigma = np.full(target_shape, np.nan, dtype=np.float32)
        target_signal = np.full(target_shape, np.nan, dtype=np.float32)
        target_reflectance = np.full(target_shape, np.nan, dtype=np.float32)
        target_count = np.zeros((8, 8), dtype=np.uint8)
        ambient = np.full((8, 8), np.nan, dtype=np.float32)

        for zone, (count, zone_ambient, values) in self._v3_zones.items():
            row, col = divmod(zone, 8)
            target_count[row, col] = min(count, targets_per_zone)
            ambient[row, col] = zone_ambient
            for target in range(targets_per_zone):
                offset = target * 5
                status, distance, sigma, signal, reflectance = values[offset : offset + 5]
                target_status[row, col, target] = status
                if distance > 0:
                    target_distance[row, col, target] = distance
                target_sigma[row, col, target] = sigma
                target_signal[row, col, target] = signal
                target_reflectance[row, col, target] = reflectance

        raw_distance = target_distance[..., 0].copy()
        filtered_distance = np.full((8, 8), np.nan, dtype=np.float32)
        primary_status = target_status[..., 0].copy()
        primary_sigma = target_sigma[..., 0].copy()
        primary_signal = target_signal[..., 0].copy()
        primary_reflectance = target_reflectance[..., 0].copy()
        for row in range(8):
            for col in range(8):
                candidates: list[tuple[float, int]] = []
                for target in range(int(target_count[row, col])):
                    distance = float(target_distance[row, col, target])
                    status = int(target_status[row, col, target])
                    if np.isfinite(distance) and distance > 0 and status in V2_VALID_STATUSES:
                        candidates.append((distance, target))
                if not candidates:
                    continue
                distance, target = min(candidates)
                filtered_distance[row, col] = distance
                primary_status[row, col] = target_status[row, col, target]
                primary_sigma[row, col] = target_sigma[row, col, target]
                primary_signal[row, col] = target_signal[row, col, target]
                primary_reflectance[row, col] = target_reflectance[row, col, target]

        self.last_frame = ToFFrame(
            distance_mm=filtered_distance,
            raw_distance_mm=raw_distance,
            status=primary_status,
            sigma_mm=primary_sigma,
            signal_kcps_spad=primary_signal,
            reflectance_percent=primary_reflectance,
            ambient_kcps_spad=ambient,
            target_count=target_count,
            stream_count=stream_count,
            sensor_temperature_c=temperature_c,
            targets_per_zone=targets_per_zone,
            source_format="TOF_FRAME_V3",
            target_distance_mm=target_distance,
            target_status_all=target_status,
            target_sigma_mm=target_sigma,
            target_signal_kcps_spad=target_signal,
            target_reflectance_percent=target_reflectance,
        )
        self.last_format = (
            f"TOF_FRAME_V3 {targets_per_zone}-target quality frame (mm)"
        )
        self._reset_v3()
        return filtered_distance

    def _decode_binary_packet(self, packet: bytes) -> np.ndarray | None:
        """Decode one already length- and CRC-validated TOF4 packet."""
        (
            magic,
            version,
            rows,
            columns,
            targets_per_zone,
            stream_count,
            temperature_c,
            payload_length,
        ) = BINARY_HEADER.unpack_from(packet)
        if (
            magic != BINARY_MAGIC
            or version != BINARY_VERSION
            or rows != 8
            or columns != 8
            or not 1 <= targets_per_zone <= 4
            or payload_length != 64 * (5 + 10 * targets_per_zone)
        ):
            return None

        zones: dict[int, tuple[int, int, tuple[int, ...]]] = {}
        offset = BINARY_HEADER.size
        for zone in range(64):
            target_count = packet[offset]
            ambient = struct.unpack_from("<I", packet, offset + 1)[0]
            offset += 5
            values: list[int] = []
            for _target in range(targets_per_zone):
                status, distance, sigma, signal, reflectance = BINARY_TARGET.unpack_from(
                    packet, offset
                )
                offset += BINARY_TARGET.size
                values.extend((status, distance, sigma, signal, reflectance))
            zones[zone] = (min(target_count, targets_per_zone), ambient, tuple(values))

        self._reset_v2()
        self._v3_header = (stream_count, temperature_c, targets_per_zone)
        self._v3_zones = zones
        grid = self._finish_v3()
        if grid is not None and self.last_frame is not None:
            self.last_frame.source_format = "TOF4_BINARY_V1"
            self.last_format = (
                f"TOF4 binary v1 {targets_per_zone}-target quality frame (mm)"
            )
        return grid

    def _consume_text_bytes(self, data: bytes) -> list[np.ndarray]:
        self._text_buffer += data.decode("utf-8", errors="replace")
        grids: list[np.ndarray] = []
        while "\n" in self._text_buffer:
            line, self._text_buffer = self._text_buffer.split("\n", 1)
            grid = self.feed_line(line)
            if grid is not None:
                grids.append(grid)
        return grids

    def feed_bytes(self, data: bytes) -> list[np.ndarray]:
        """Consume arbitrary serial chunks and return every complete frame.

        This accepts the CRC-protected binary protocol and keeps backward
        compatibility with the earlier line-oriented text protocols.
        """
        self._byte_buffer.extend(data)
        grids: list[np.ndarray] = []

        while self._byte_buffer:
            magic_index = self._byte_buffer.find(BINARY_MAGIC)
            if magic_index < 0:
                keep = 0
                for prefix_length in range(1, len(BINARY_MAGIC)):
                    if self._byte_buffer.endswith(BINARY_MAGIC[:prefix_length]):
                        keep = prefix_length
                consume = len(self._byte_buffer) - keep
                if consume:
                    grids.extend(self._consume_text_bytes(bytes(self._byte_buffer[:consume])))
                    del self._byte_buffer[:consume]
                break

            if magic_index > 0:
                grids.extend(
                    self._consume_text_bytes(bytes(self._byte_buffer[:magic_index]))
                )
                del self._byte_buffer[:magic_index]

            if len(self._byte_buffer) < BINARY_HEADER.size:
                break
            try:
                header = BINARY_HEADER.unpack_from(self._byte_buffer)
            except struct.error:
                break
            _, version, rows, columns, targets, _, _, payload_length = header
            expected_payload = 64 * (5 + 10 * targets) if 1 <= targets <= 4 else -1
            if (
                version != BINARY_VERSION
                or rows != 8
                or columns != 8
                or payload_length != expected_payload
            ):
                del self._byte_buffer[0]
                continue

            packet_size = BINARY_HEADER.size + payload_length + 4
            if len(self._byte_buffer) < packet_size:
                break
            packet = bytes(self._byte_buffer[:packet_size])
            expected_crc = struct.unpack_from("<I", packet, packet_size - 4)[0]
            actual_crc = zlib.crc32(packet[:-4])
            if actual_crc != expected_crc:
                del self._byte_buffer[0]
                continue

            del self._byte_buffer[:packet_size]
            grid = self._decode_binary_packet(packet)
            if grid is not None:
                grids.append(grid)

        return grids

    def feed_line(self, line: str) -> np.ndarray | None:
        """Consume one serial line and return a complete millimeter grid when ready."""
        stripped = line.strip()
        v3_header = V3_HEADER_RE.match(stripped)
        if v3_header:
            targets_per_zone = int(v3_header.group(3))
            self._reset_v2()
            if not 1 <= targets_per_zone <= 4:
                self._reset_v3()
                return None
            self._v3_header = (
                int(v3_header.group(1)),
                int(v3_header.group(2)),
                targets_per_zone,
            )
            self._v3_zones.clear()
            return None

        v2_header = V2_HEADER_RE.match(stripped)
        if v2_header:
            targets_per_zone = int(v2_header.group(3))
            self._reset_v3()
            self._v2_header = (
                int(v2_header.group(1)),
                int(v2_header.group(2)),
                targets_per_zone,
            )
            self._v2_zones.clear()
            return None

        if stripped == V2_END:
            if self._v3_header is not None:
                return self._finish_v3()
            return self._finish_v2()

        if stripped.startswith("Z,") and self._v3_header is not None:
            targets_per_zone = self._v3_header[2]
            tokens = stripped.split(",")
            if len(tokens) != 4 + 5 * targets_per_zone:
                self._reset_v3()
                return None
            try:
                zone = int(tokens[1])
                count = int(tokens[2])
                ambient = int(tokens[3])
                target_values = tuple(int(value) for value in tokens[4:])
            except ValueError:
                self._reset_v3()
                return None
            valid_targets = all(
                0 <= target_values[offset] <= 255
                and -32768 <= target_values[offset + 1] <= 32767
                and 0 <= target_values[offset + 2] <= 65535
                and 0 <= target_values[offset + 3] <= 4294967295
                and 0 <= target_values[offset + 4] <= 255
                for offset in range(0, 5 * targets_per_zone, 5)
            )
            if not (
                0 <= zone < 64
                and 0 <= count <= targets_per_zone
                and 0 <= ambient <= 4294967295
                and valid_targets
            ):
                self._reset_v3()
                return None
            self._v3_zones[zone] = (count, ambient, target_values)
            return None

        if stripped.startswith("Z,") and self._v2_header is not None:
            tokens = stripped.split(",")
            if len(tokens) != 9:
                self._reset_v2()
                return None
            try:
                zone, count, status, distance, sigma, signal, reflectance, ambient = (
                    int(value) for value in tokens[1:]
                )
            except ValueError:
                self._reset_v2()
                return None
            if not (
                0 <= zone < 64
                and 0 <= count <= 4
                and 0 <= status <= 255
                and -32768 <= distance <= 32767
                and 0 <= sigma <= 65535
                and 0 <= signal <= 4294967295
                and 0 <= reflectance <= 255
                and 0 <= ambient <= 4294967295
            ):
                self._reset_v2()
                return None
            self._v2_zones[zone] = (
                count,
                status,
                distance,
                sigma,
                signal,
                reflectance,
                ambient,
            )
            return None

        header = MATRIX_HEADER_RE.search(line)
        if header:
            self._reset_v2()
            self._reset_v3()
            self._matrix_unit = header.group(1).lower()
            self._matrix_rows.clear()
            return None

        row_match = MATRIX_ROW_RE.match(line)
        if row_match and self._matrix_unit is not None:
            row_index = int(row_match.group(1))
            tokens = row_match.group(2).split()
            if len(tokens) != 8:
                # A partial/interleaved serial line cannot be trusted as one zone row.
                self._matrix_rows.clear()
                return None
            try:
                values = [parse_value(token) for token in tokens]
            except ValueError:
                self._matrix_rows.clear()
                return None

            if row_index == 0:
                self._matrix_rows.clear()
            self._matrix_rows[row_index] = values
            if set(self._matrix_rows) != set(range(8)):
                return None

            grid = np.asarray([self._matrix_rows[index] for index in range(8)], dtype=np.float32)
            if self._matrix_unit == "cm":
                grid *= 10.0
            self._matrix_rows.clear()
            self.last_format = f"8x8 matrix ({self._matrix_unit})"
            self.last_frame = ToFFrame(
                distance_mm=grid,
                raw_distance_mm=grid.copy(),
                source_format=self.last_format,
            )
            return grid

        if "," in line:
            try:
                grid = parse_line(line)
            except ValueError:
                return None
            self.last_format = f"{grid.shape[0]}x{grid.shape[1]} CSV (mm)"
            self.last_frame = ToFFrame(
                distance_mm=grid,
                raw_distance_mm=grid.copy(),
                source_format=self.last_format,
            )
            return grid
        return None


def main() -> None:
    args = parse_args()
    try:
        import serial
    except ImportError:
        print("pyserial is not installed. Run: python -m pip install pyserial", file=sys.stderr)
        raise SystemExit(2)

    try:
        with serial.Serial(args.port, args.baud, timeout=args.timeout) as connection:
            stream_parser = ToFStreamParser()
            print(
                f"Waiting for CSV-mm or an 8x8 Distance Matrix (cm/mm) from {args.port}...",
                file=sys.stderr,
            )
            while True:
                raw = connection.read(connection.in_waiting or 1)
                if not raw:
                    print("Serial read timed out; still waiting...", file=sys.stderr)
                    continue
                grids = stream_parser.feed_bytes(raw)
                if not grids:
                    continue
                grid = grids[-1]
                break
    except (OSError, serial.SerialException) as error:
        print(f"Could not read {args.port}: {error}", file=sys.stderr)
        raise SystemExit(1) from error
    except KeyboardInterrupt:
        print("Stopped before a valid ToF grid was received.", file=sys.stderr)
        raise SystemExit(130)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        for row in grid:
            writer.writerow(["nan" if not np.isfinite(value) else f"{value:.3f}" for value in row])
    valid_count = int(np.count_nonzero(np.isfinite(grid)))
    print(f"Detected input format: {stream_parser.last_format}")
    print(
        f"Saved {grid.shape[0]}x{grid.shape[1]} ToF grid "
        f"({valid_count} valid zones, millimeters) to {out_path}"
    )
    frame = stream_parser.last_frame
    if args.quality_out and frame is not None and frame.status is not None:
        quality_path = Path(args.quality_out)
        quality_path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            quality_path,
            raw_distance_mm=frame.raw_distance_mm,
            distance_mm=frame.distance_mm,
            status=frame.status,
            sigma_mm=frame.sigma_mm,
            signal_kcps_spad=frame.signal_kcps_spad,
            reflectance_percent=frame.reflectance_percent,
            ambient_kcps_spad=frame.ambient_kcps_spad,
            target_count=frame.target_count,
            stream_count=np.asarray(frame.stream_count, dtype=np.uint32),
            sensor_temperature_c=np.asarray(frame.sensor_temperature_c, dtype=np.int16),
            targets_per_zone=np.asarray(frame.targets_per_zone, dtype=np.uint8),
            **(
                {
                    "target_distance_mm": frame.target_distance_mm,
                    "target_status_all": frame.target_status_all,
                    "target_sigma_mm": frame.target_sigma_mm,
                    "target_signal_kcps_spad": frame.target_signal_kcps_spad,
                    "target_reflectance_percent": frame.target_reflectance_percent,
                }
                if frame.target_distance_mm is not None
                else {}
            ),
        )
        print(f"Saved sensor-native quality arrays to {quality_path}")
    elif args.quality_out:
        print(
            "Native quality was not present in this legacy frame; no quality file was saved.",
            file=sys.stderr,
        )


if __name__ == "__main__":
    main()

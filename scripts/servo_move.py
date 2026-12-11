#!/usr/bin/env python3
"""Move the verified 12 V servo by a relative angle."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time


PROJECT_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = PROJECT_ROOT / "ros2_ws" / "src" / "tof_human_tracker"
sys.path.insert(0, str(PACKAGE_ROOT))

from tof_human_tracker.scservo_sdk import COMM_SUCCESS, PortHandler, sms_sts


DEFAULT_PORT = "/dev/ttyUSB0"
POSITION_MAX = 4095


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Fast relative move for the verified 12 V yaw servo (ID 3)."
    )
    parser.add_argument(
        "angle_deg",
        type=float,
        help="relative angle: positive or negative, limited to +/-90 degrees",
    )
    parser.add_argument("--speed", type=int, default=20, help="speed, default 20")
    parser.add_argument("--acc", type=int, default=50, help="acceleration, default 50")
    parser.add_argument("--id", type=int, default=3, help="servo ID, default 3")
    parser.add_argument("--port", default=DEFAULT_PORT)
    return parser.parse_args()


def check_reply(handler, result: int, error: int, operation: str) -> None:
    if result != COMM_SUCCESS:
        raise RuntimeError(f"{operation}: {handler.getTxRxResult(result)}")
    if error:
        raise RuntimeError(f"{operation}: {handler.getRxPacketError(error)}")


def main() -> int:
    args = parse_args()
    if not -90.0 <= args.angle_deg <= 90.0 or args.angle_deg == 0.0:
        raise SystemExit("angle must be non-zero and between -90 and +90 degrees")
    if not 1 <= args.speed <= 1000:
        raise SystemExit("speed must be between 1 and 1000")
    if not 0 <= args.acc <= 254:
        raise SystemExit("acc must be between 0 and 254")

    port = PortHandler(args.port)
    handler = sms_sts(port)
    if not port.openPort():
        raise SystemExit(f"failed to open {args.port}; stop the ROS tracker first")
    if not port.setBaudRate(1_000_000):
        port.closePort()
        raise SystemExit("failed to set servo baud rate to 1000000")

    try:
        start, result, error = handler.ReadPos(args.id)
        check_reply(handler, result, error, "read position")
        voltage_raw, result, error = handler.read1ByteTxRx(args.id, 62)
        check_reply(handler, result, error, "read voltage")
        voltage_v = voltage_raw * 0.1
        if not 10.0 <= voltage_v <= 13.0:
            raise RuntimeError(
                f"refusing motion: servo reports {voltage_v:.1f} V, expected 10.0-13.0 V"
            )

        result, error = handler.write1ByteTxRx(args.id, 40, 1)
        check_reply(handler, result, error, "enable torque")

        delta_steps = round(args.angle_deg / 360.0 * POSITION_MAX)
        target = start + delta_steps
        if not 0 <= target <= POSITION_MAX:
            raise RuntimeError(
                f"target {target} is outside 0-{POSITION_MAX}; move in the other direction"
            )

        result, error = handler.WritePosEx(
            args.id, target, args.speed, args.acc
        )
        check_reply(handler, result, error, "write position")

        deadline = time.monotonic() + 5.0
        present = start
        while time.monotonic() < deadline:
            time.sleep(0.05)
            present, result, error = handler.ReadPos(args.id)
            check_reply(handler, result, error, "read moving position")
            if abs(present - target) <= 3:
                break

        actual_deg = (present - start) * 360.0 / POSITION_MAX
        print(
            f"Moved {actual_deg:+.2f} deg: {start} -> {present} "
            f"(target {target}, {voltage_v:.1f} V)"
        )
        return 0 if abs(present - target) <= 5 else 2
    finally:
        port.closePort()


if __name__ == "__main__":
    raise SystemExit(main())

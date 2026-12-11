#!/usr/bin/env python3
"""Release or permanently set the yaw servo's mechanical middle pose."""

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
TORQUE_ENABLE_ADDRESS = 40
PRESENT_VOLTAGE_ADDRESS = 62
MIDDLE_POSITION = 2048


def check_reply(handler, result: int, error: int, operation: str) -> None:
    if result != COMM_SUCCESS:
        raise RuntimeError(f"{operation}: {handler.getTxRxResult(result)}")
    if error:
        raise RuntimeError(f"{operation}: {handler.getRxPacketError(error)}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Release ID 3 for hand alignment or save the current pose as middle."
    )
    parser.add_argument("action", choices=("loosen", "calibrate", "status"))
    parser.add_argument("--id", type=int, default=3)
    parser.add_argument("--port", default=DEFAULT_PORT)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    port = PortHandler(args.port)
    handler = sms_sts(port)
    if not port.openPort():
        raise SystemExit(f"failed to open {args.port}; stop the ROS tracker first")
    if not port.setBaudRate(1_000_000):
        port.closePort()
        raise SystemExit("failed to set servo baud rate to 1000000")

    try:
        voltage_raw, result, error = handler.read1ByteTxRx(
            args.id, PRESENT_VOLTAGE_ADDRESS
        )
        check_reply(handler, result, error, "read voltage")
        position, result, error = handler.ReadPos(args.id)
        check_reply(handler, result, error, "read position")

        if args.action == "loosen":
            result, error = handler.write1ByteTxRx(
                args.id, TORQUE_ENABLE_ADDRESS, 0
            )
            check_reply(handler, result, error, "disable torque")
            print(
                f"Servo ID {args.id} is loose. Rotate it by hand to the true "
                "straight-ahead pose, then run this script with 'calibrate'."
            )
            return 0

        if args.action == "calibrate":
            # STS one-key midpoint command: store the current stationary shaft
            # pose as encoder position 2048 without rotating it.
            result, error = handler.write1ByteTxRx(
                args.id, TORQUE_ENABLE_ADDRESS, 128
            )
            check_reply(handler, result, error, "set current pose as middle")
            time.sleep(0.2)
            position, result, error = handler.ReadPos(args.id)
            check_reply(handler, result, error, "verify middle position")
            if abs(int(position) - MIDDLE_POSITION) > 10:
                raise RuntimeError(
                    f"middle calibration failed: expected {MIDDLE_POSITION}, got {position}"
                )
            result, error = handler.write1ByteTxRx(
                args.id, TORQUE_ENABLE_ADDRESS, 1
            )
            check_reply(handler, result, error, "enable torque")
            print(
                f"Fixed middle saved: ID {args.id}, position {position}, "
                f"voltage {voltage_raw * 0.1:.1f} V."
            )
            return 0

        torque, result, error = handler.read1ByteTxRx(
            args.id, TORQUE_ENABLE_ADDRESS
        )
        check_reply(handler, result, error, "read torque state")
        print(
            f"ID {args.id}: position {position}, torque {torque}, "
            f"voltage {voltage_raw * 0.1:.1f} V"
        )
        return 0
    finally:
        port.closePort()


if __name__ == "__main__":
    raise SystemExit(main())

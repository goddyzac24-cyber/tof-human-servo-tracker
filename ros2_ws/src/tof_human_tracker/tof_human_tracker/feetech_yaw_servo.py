"""Small safe wrapper around the provided SCServoSDK for STS3215 yaw control."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .scservo_sdk import COMM_SUCCESS, PortHandler, sms_sts


POSITION_MAX = 4095
POSITION_CENTER = 2048
SMS_STS_MODE_ADDRESS = 33
SMS_STS_SERVO_MODE = 0
SMS_STS_WHEEL_MODE = 1
SMS_STS_TORQUE_ENABLE_ADDRESS = 40
SMS_STS_PRESENT_VOLTAGE_ADDRESS = 62
# This stand uses the 12 V-labelled STS-compatible servo verified on hardware.
# Keep a narrow guard around a nominal 12 V supply so wiring faults are still
# rejected before any motion command is sent.
STS3215_MINIMUM_VOLTAGE_V = 10.0
STS3215_MAXIMUM_VOLTAGE_V = 13.0


def position_to_degrees(position: int) -> float:
    return float(position) / POSITION_MAX * 360.0


def degrees_to_position(angle_deg: float) -> int:
    if not 0.0 <= angle_deg <= 360.0:
        raise ValueError("physical servo angle must be between 0 and 360 degrees")
    return int(round(angle_deg / 360.0 * POSITION_MAX))


@dataclass(frozen=True)
class ServoCommand:
    relative_yaw_deg: float
    physical_angle_deg: float
    position: int


class FeetechYawServo:
    """Control one STS3215 in position mode without commanding it on open/close."""

    def __init__(
        self,
        *,
        port: str,
        baudrate: int = 1_000_000,
        motor_id: int = 3,
        speed: int = 20,
        acceleration: int = 50,
        physical_direction: int = 1,
    ) -> None:
        if motor_id < 0 or motor_id > 253:
            raise ValueError("motor_id must be between 0 and 253")
        if speed <= 0:
            raise ValueError("speed must be positive")
        if acceleration < 0 or acceleration > 254:
            raise ValueError("acceleration must be between 0 and 254")
        if physical_direction not in {-1, 1}:
            raise ValueError("physical_direction must be -1 or 1")
        self.port = port
        self.baudrate = baudrate
        self.motor_id = motor_id
        self.speed = speed
        self.acceleration = acceleration
        self.physical_direction = physical_direction
        self._port_handler = None
        self._packet_handler = None
        self._neutral_angle_deg = float("nan")

    @property
    def neutral_angle_deg(self) -> float:
        return self._neutral_angle_deg

    def _check(self, communication_result: int, error: int = 0) -> None:
        if communication_result != COMM_SUCCESS:
            raise RuntimeError(self._packet_handler.getTxRxResult(communication_result))
        if error:
            raise RuntimeError(self._packet_handler.getRxPacketError(error))

    def open(self) -> float:
        self._port_handler = PortHandler(self.port)
        self._packet_handler = sms_sts(self._port_handler)
        if not self._port_handler.openPort():
            raise RuntimeError(f"failed to open FE-URT2 port {self.port}")
        if not self._port_handler.setBaudRate(self.baudrate):
            self.close()
            raise RuntimeError(f"failed to set servo baud rate {self.baudrate}")

        mode, communication_result, error = self._packet_handler.read1ByteTxRx(
            self.motor_id, SMS_STS_MODE_ADDRESS
        )
        self._check(communication_result, error)
        if int(mode) == SMS_STS_WHEEL_MODE:
            communication_result, error = self._packet_handler.WriteSpec(
                self.motor_id, 0, self.acceleration
            )
            self._check(communication_result, error)
            communication_result, error = self._packet_handler.write1ByteTxRx(
                self.motor_id, SMS_STS_MODE_ADDRESS, SMS_STS_SERVO_MODE
            )
            self._check(communication_result, error)
        elif int(mode) != SMS_STS_SERVO_MODE:
            self.close()
            raise RuntimeError(f"unsupported STS3215 mode {mode}; expected position mode")

        voltage_raw, communication_result, error = (
            self._packet_handler.read1ByteTxRx(
                self.motor_id, SMS_STS_PRESENT_VOLTAGE_ADDRESS
            )
        )
        self._check(communication_result, error)
        voltage_v = float(voltage_raw) * 0.1
        if not STS3215_MINIMUM_VOLTAGE_V <= voltage_v <= STS3215_MAXIMUM_VOLTAGE_V:
            self.close()
            raise RuntimeError(
                f"STS3215 reports {voltage_v:.1f} V; required operating range is "
                f"{STS3215_MINIMUM_VOLTAGE_V:.1f}-{STS3215_MAXIMUM_VOLTAGE_V:.1f} V. "
                "Connect a suitable external servo power supply before enabling motion."
            )

        communication_result, error = self._packet_handler.write1ByteTxRx(
            self.motor_id, SMS_STS_TORQUE_ENABLE_ADDRESS, 1
        )
        self._check(communication_result, error)

        # ID 3 is mechanically calibrated once by scripts/servo_origin.py.
        # Tracking must always use that persistent 2048 pose as zero; using the
        # current position here would silently redefine straight-ahead whenever
        # the support happened to be moved before launch.
        self._neutral_angle_deg = position_to_degrees(POSITION_CENTER)
        return self._neutral_angle_deg

    def close(self) -> None:
        if self._port_handler is not None:
            try:
                self._port_handler.closePort()
            finally:
                self._port_handler = None
                self._packet_handler = None

    def read_physical_angle(self) -> float:
        if self._packet_handler is None:
            raise RuntimeError("servo port is not open")
        position, communication_result, error = self._packet_handler.ReadPos(
            self.motor_id
        )
        self._check(communication_result, error)
        return position_to_degrees(position)

    def resolve_command(self, relative_yaw_deg: float) -> ServoCommand:
        if not np.isfinite(self._neutral_angle_deg):
            raise RuntimeError("servo neutral angle has not been captured")
        physical = float(
            np.clip(
                self._neutral_angle_deg
                + self.physical_direction * float(relative_yaw_deg),
                0.0,
                360.0,
            )
        )
        return ServoCommand(relative_yaw_deg, physical, degrees_to_position(physical))

    def write_relative_yaw(self, relative_yaw_deg: float) -> ServoCommand:
        if self._packet_handler is None:
            raise RuntimeError("servo port is not open")
        command = self.resolve_command(relative_yaw_deg)
        added = self._packet_handler.SyncWritePosEx(
            self.motor_id,
            command.position,
            self.speed,
            self.acceleration,
        )
        if added is not True:
            raise RuntimeError("failed to add STS3215 sync-write parameters")
        communication_result = self._packet_handler.groupSyncWrite.txPacket()
        self._packet_handler.groupSyncWrite.clearParam()
        self._check(communication_result)
        return command

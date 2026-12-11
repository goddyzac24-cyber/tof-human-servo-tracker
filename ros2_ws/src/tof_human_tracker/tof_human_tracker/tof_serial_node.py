"""Publish parsed VL53L5CX serial frames as typed ROS 2 messages."""

from __future__ import annotations

import time

import numpy as np
import rclpy
from tof_tracking_msgs.msg import ToFFrame as ToFFrameMsg
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from .tof_stream import ToFStreamParser


def _flat(values, dtype):
    if values is None:
        return []
    return np.asarray(values, dtype=dtype).reshape(-1).tolist()


class ToFSerialNode(Node):
    def __init__(self) -> None:
        super().__init__("tof_serial")
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 1_000_000)
        self.declare_parameter("timeout", 0.05)
        self.declare_parameter("reconnect_delay", 2.0)
        self.declare_parameter("frame_id", "tof_link")
        self._parser_type = ToFStreamParser
        self._parser = ToFStreamParser()
        self._connection = None
        self._last_connect_attempt = 0.0
        self._publisher = self.create_publisher(
            ToFFrameMsg, "/tof/frame", qos_profile_sensor_data
        )
        self._timer = self.create_timer(0.002, self._poll)
        self.get_logger().info(
            f"Publishing {self.get_parameter('port').value} at "
            f"{self.get_parameter('baud').value} baud on /tof/frame"
        )

    def _connect(self) -> bool:
        now = time.monotonic()
        delay = float(self.get_parameter("reconnect_delay").value)
        if now - self._last_connect_attempt < delay:
            return False
        self._last_connect_attempt = now
        try:
            import serial

            self._connection = serial.Serial(
                self.get_parameter("port").value,
                int(self.get_parameter("baud").value),
                timeout=float(self.get_parameter("timeout").value),
            )
            self._connection.reset_input_buffer()
            self._parser = self._parser_type()
            self.get_logger().info("ToF serial connection opened")
            return True
        except Exception as error:
            self.get_logger().warning(f"Waiting for ToF serial device: {error}")
            self._connection = None
            return False

    def _poll(self) -> None:
        if self._connection is None and not self._connect():
            return
        try:
            raw = self._connection.read(self._connection.in_waiting or 1)
            if not raw:
                return
            for _grid in self._parser.feed_bytes(raw):
                if self._parser.last_frame is not None:
                    self._publisher.publish(self._to_message(self._parser.last_frame))
        except Exception as error:
            self.get_logger().error(f"ToF serial read failed; reconnecting: {error}")
            try:
                self._connection.close()
            except Exception:
                pass
            self._connection = None

    def _to_message(self, frame) -> ToFFrameMsg:
        rows, columns = frame.distance_mm.shape
        message = ToFFrameMsg()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.get_parameter("frame_id").value
        message.rows = rows
        message.columns = columns
        message.targets_per_zone = int(frame.targets_per_zone)
        message.stream_count = int(frame.stream_count or 0)
        message.sensor_temperature_c = int(frame.sensor_temperature_c or 0)
        message.source_format = str(frame.source_format)
        message.distance_mm = _flat(frame.distance_mm, np.float32)
        message.raw_distance_mm = _flat(frame.raw_distance_mm, np.float32)
        message.status = _flat(frame.status, np.uint8)
        message.sigma_mm = _flat(frame.sigma_mm, np.float32)
        message.signal_kcps_spad = _flat(frame.signal_kcps_spad, np.float32)
        message.reflectance_percent = _flat(frame.reflectance_percent, np.float32)
        message.ambient_kcps_spad = _flat(frame.ambient_kcps_spad, np.float32)
        message.target_count = _flat(frame.target_count, np.uint8)
        message.target_distance_mm = _flat(frame.target_distance_mm, np.float32)
        message.target_status = _flat(frame.target_status_all, np.uint8)
        message.target_sigma_mm = _flat(frame.target_sigma_mm, np.float32)
        message.target_signal_kcps_spad = _flat(frame.target_signal_kcps_spad, np.float32)
        message.target_reflectance_percent = _flat(
            frame.target_reflectance_percent, np.float32
        )
        return message

    def destroy_node(self):
        if self._connection is not None:
            self._connection.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ToFSerialNode()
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

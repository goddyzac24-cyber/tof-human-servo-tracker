"""Launch fixed STM32 ToF input and absolute FE-URT2/STS3215 yaw tracking."""

from __future__ import annotations

from glob import glob
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _project_root() -> str:
    requested = os.environ.get("TOF_PROJECT_ROOT")
    return str(Path(requested).resolve()) if requested else str(Path.cwd())


def _first_device(pattern: str, fallback: str) -> str:
    matches = sorted(glob(pattern))
    return matches[0] if matches else fallback


def generate_launch_description() -> LaunchDescription:
    tof_default = _first_device(
        "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_*-if02",
        "/dev/ttyACM1",
    )
    servo_default = _first_device(
        "/dev/serial/by-id/usb-1a86_USB_Single_Serial_*-if00",
        "/dev/ttyACM0",
    )
    arguments = [
        DeclareLaunchArgument("project_root", default_value=_project_root()),
        DeclareLaunchArgument("tof_port", default_value=tof_default),
        DeclareLaunchArgument("tof_baud", default_value="1000000"),
        DeclareLaunchArgument("servo_port", default_value=servo_default),
        DeclareLaunchArgument("servo_baudrate", default_value="1000000"),
        DeclareLaunchArgument("servo_motor_id", default_value="3"),
        DeclareLaunchArgument("servo_speed", default_value="160"),
        DeclareLaunchArgument("servo_acceleration", default_value="50"),
        DeclareLaunchArgument("servo_direction", default_value="1"),
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("use_viewer", default_value="true"),
        DeclareLaunchArgument("calibration_frames", default_value="0"),
        # The fixed ToF is mounted upside down relative to the former setup.
        # 270 degrees is the old 90-degree correction plus a 180-degree flip.
        DeclareLaunchArgument("rotation_deg_ccw", default_value="270"),
        DeclareLaunchArgument("horizontal_fov_deg", default_value="44.064190608084"),
        DeclareLaunchArgument("vertical_fov_deg", default_value="45.7153564227393"),
        DeclareLaunchArgument("minimum_depth_m", default_value="0.20"),
        DeclareLaunchArgument("maximum_depth_m", default_value="2.0"),
        DeclareLaunchArgument("person_depth_gate_m", default_value="0.75"),
        DeclareLaunchArgument("minimum_person_zones", default_value="2"),
        DeclareLaunchArgument("person_cluster_distance_m", default_value="0.30"),
        DeclareLaunchArgument("background_frames", default_value="15"),
        DeclareLaunchArgument("background_threshold_m", default_value="0.20"),
        DeclareLaunchArgument("ignored_bottom_rows", default_value="1"),
        DeclareLaunchArgument("minimum_person_rows", default_value="2"),
        DeclareLaunchArgument("minimum_detection_frames", default_value="3"),
        DeclareLaunchArgument("deadband_deg", default_value="1.0"),
        DeclareLaunchArgument("maximum_step_deg", default_value="6.4"),
        DeclareLaunchArgument("maximum_yaw_deg", default_value="45.0"),
        DeclareLaunchArgument("command_rate_hz", default_value="5.0"),
        # The servo pivot is 1 cm left of the fixed ToF centre (+X is right).
        DeclareLaunchArgument("servo_offset_x_m", default_value="-0.01"),
        DeclareLaunchArgument("servo_offset_z_m", default_value="0.0"),
        DeclareLaunchArgument("tof_to_servo_yaw_offset_deg", default_value="0.0"),
        DeclareLaunchArgument("left_yaw_scale", default_value="1.15"),
        DeclareLaunchArgument("right_yaw_scale", default_value="1.25"),
        DeclareLaunchArgument("bearing_median_window", default_value="3"),
        DeclareLaunchArgument("bearing_smoothing_alpha", default_value="0.45"),
    ]
    tof_serial = Node(
        package="tof_human_tracker",
        executable="tof_serial_node",
        name="tof_serial",
        output="screen",
        parameters=[{
            "port": LaunchConfiguration("tof_port"),
            "baud": LaunchConfiguration("tof_baud"),
        }],
    )
    tracker = Node(
        package="tof_human_tracker",
        executable="tof_servo_tracker_node",
        name="tof_servo_tracker",
        output="screen",
        parameters=[{
            "calibration_frames": LaunchConfiguration("calibration_frames"),
            "rotation_deg_ccw": LaunchConfiguration("rotation_deg_ccw"),
            "horizontal_fov_deg": LaunchConfiguration("horizontal_fov_deg"),
            "vertical_fov_deg": LaunchConfiguration("vertical_fov_deg"),
            "minimum_depth_m": LaunchConfiguration("minimum_depth_m"),
            "maximum_depth_m": LaunchConfiguration("maximum_depth_m"),
            "person_depth_gate_m": LaunchConfiguration("person_depth_gate_m"),
            "minimum_person_zones": LaunchConfiguration("minimum_person_zones"),
            "person_cluster_distance_m": LaunchConfiguration(
                "person_cluster_distance_m"
            ),
            "background_frames": LaunchConfiguration("background_frames"),
            "background_threshold_m": LaunchConfiguration(
                "background_threshold_m"
            ),
            "ignored_bottom_rows": LaunchConfiguration("ignored_bottom_rows"),
            "minimum_person_rows": LaunchConfiguration("minimum_person_rows"),
            "minimum_detection_frames": LaunchConfiguration(
                "minimum_detection_frames"
            ),
            "deadband_deg": LaunchConfiguration("deadband_deg"),
            "maximum_step_deg": LaunchConfiguration("maximum_step_deg"),
            "maximum_yaw_deg": LaunchConfiguration("maximum_yaw_deg"),
            "command_rate_hz": LaunchConfiguration("command_rate_hz"),
            "servo_offset_x_m": LaunchConfiguration("servo_offset_x_m"),
            "servo_offset_z_m": LaunchConfiguration("servo_offset_z_m"),
            "tof_to_servo_yaw_offset_deg": LaunchConfiguration(
                "tof_to_servo_yaw_offset_deg"
            ),
            "left_yaw_scale": LaunchConfiguration("left_yaw_scale"),
            "right_yaw_scale": LaunchConfiguration("right_yaw_scale"),
            "bearing_median_window": LaunchConfiguration(
                "bearing_median_window"
            ),
            "bearing_smoothing_alpha": LaunchConfiguration(
                "bearing_smoothing_alpha"
            ),
            "dry_run": LaunchConfiguration("dry_run"),
            "servo_port": LaunchConfiguration("servo_port"),
            "servo_baudrate": LaunchConfiguration("servo_baudrate"),
            "servo_motor_id": LaunchConfiguration("servo_motor_id"),
            "servo_speed": LaunchConfiguration("servo_speed"),
            "servo_acceleration": LaunchConfiguration("servo_acceleration"),
            "servo_direction": LaunchConfiguration("servo_direction"),
        }],
    )
    viewer = Node(
        package="tof_human_tracker",
        executable="tof_servo_tracker_viewer_node",
        name="tof_servo_tracker_viewer",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_viewer")),
        parameters=[{
            "project_root": LaunchConfiguration("project_root"),
            "minimum_depth_m": LaunchConfiguration("minimum_depth_m"),
            "maximum_depth_m": LaunchConfiguration("maximum_depth_m"),
            "horizontal_fov_deg": LaunchConfiguration("horizontal_fov_deg"),
            "vertical_fov_deg": LaunchConfiguration("vertical_fov_deg"),
        }],
    )
    return LaunchDescription([*arguments, tof_serial, tracker, viewer])

from glob import glob

from setuptools import find_packages, setup


package_name = "tof_human_tracker"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=("test",)),
    package_data={"tof_human_tracker.scservo_sdk": ["SCServoSDK_LICENSE.txt"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "pyserial>=3.5"],
    zip_safe=True,
    maintainer="goddyzac24-cyber",
    maintainer_email="maintainer@example.com",
    description="Fixed VL53L5CX human tracking and STS3215 yaw-servo control",
    license="MIT",
    entry_points={
        "console_scripts": [
            "tof_serial_node = tof_human_tracker.tof_serial_node:main",
            "tof_servo_tracker_node = tof_human_tracker.tof_servo_tracker_node:main",
            "tof_servo_tracker_viewer_node = tof_human_tracker.tof_servo_tracker_viewer_node:main",
        ],
    },
)

import os
from glob import glob

from setuptools import find_packages, setup


package_name = "foundationpose_robot_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yml")),
        (os.path.join("share", package_name, "config"), glob("config/*.xml")),
        (os.path.join("share", package_name, "config"), glob("config/*.rviz")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yuanlf",
    maintainer_email="yuanlf@example.com",
    description="FoundationPose ROS 2 robot bridge and eye-to-hand calibration",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pose_relay = foundationpose_robot_bridge.pose_relay:main",
            "pose_receiver = foundationpose_robot_bridge.pose_receiver:main",
            "collision_scene = foundationpose_robot_bridge.collision_scene:main",
            "static_calibration_publisher = foundationpose_robot_bridge.static_calibration_publisher:main",
            "stable_marker_tf = foundationpose_robot_bridge.stable_marker_tf:main",
            "table_rgb_publisher = foundationpose_robot_bridge.table_rgb_publisher:main",
        ],
    },
)

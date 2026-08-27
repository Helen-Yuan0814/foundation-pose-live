import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("foundationpose_robot_bridge")
    return LaunchDescription(
        [
            Node(
                package="foundationpose_robot_bridge",
                executable="pose_relay",
                name="foundationpose_pose_relay",
                output="screen",
                parameters=[
                    os.path.join(package_share, "config", "bridge_params.yml"),
                    {
                        "object_registry": os.path.join(
                            package_share, "config", "robot_objects.yml"
                        )
                    },
                ],
            )
        ]
    )

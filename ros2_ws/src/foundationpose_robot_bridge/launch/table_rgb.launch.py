import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    profile = os.path.join(get_package_share_directory('foundationpose_robot_bridge'),
                           'config', 'table_rgb_udp.xml')
    return LaunchDescription([
        Node(package='foundationpose_robot_bridge', executable='table_rgb_publisher',
             name='table_rgb_publisher', output='screen',
             additional_env={'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                             'FASTRTPS_DEFAULT_PROFILES_FILE': profile}),
    ])

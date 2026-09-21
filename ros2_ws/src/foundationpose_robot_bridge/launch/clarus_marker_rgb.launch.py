"""Publish dual-camera marker poses, calibrated TF, and table RGB."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('foundationpose_robot_bridge'), 'config')
    parameters = os.path.join(config, 'dual_camera_bridge_params.yml')
    marker_parameters = os.path.join(config, 'clarus_marker_bridge_params.yml')
    registry = os.path.join(config, 'clarus_marker_objects.yml')
    nodes = []
    for camera in ('primary', 'table'):
        nodes.append(Node(
            package='foundationpose_robot_bridge', executable='static_calibration_publisher',
            name=f'foundationpose_{camera}_calibration', output='screen',
            parameters=[{'calibration_file': os.path.join(config, f'calibration_dual_{camera}.yml')}]))
    for executable in ('pose_relay', 'pose_receiver'):
        node_parameters = [parameters]
        if executable == 'pose_receiver':
            node_parameters.append(marker_parameters)
        node_parameters.append({'object_registry': registry})
        nodes.append(Node(
            package='foundationpose_robot_bridge', executable=executable,
            name=f'foundationpose_{executable}', output='screen',
            parameters=node_parameters))
    nodes.append(Node(
        package='foundationpose_robot_bridge', executable='table_rgb_publisher',
        name='table_rgb_publisher', output='screen',
        additional_env={
            'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
            'FASTRTPS_DEFAULT_PROFILES_FILE': os.path.join(config, 'table_rgb_udp.xml'),
        }))
    return LaunchDescription(nodes)

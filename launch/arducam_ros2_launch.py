import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('arducam_ros_driver')
    arducam_yaml = os.path.join(pkg_dir, 'config', 'arducam.yaml')

    # node5: publisher-thread fix, max-buffers=3, base_time async fix
    return LaunchDescription([
        Node(
            package='arducam_ros_driver',
            executable='image_publish5',
            name='image_publish5',
            output='screen',
            parameters=[arducam_yaml],
        )
    ])

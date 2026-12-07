from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory('potential_field_nav')
    params = os.path.join(pkg_share, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='potential_field_nav',
            executable='potential_field_navigator',
            name='potential_field_navigator',
            output='screen',
            parameters=[params],
            remappings=[
                ('/scan', '/scan'),
                ('/odom', '/odom'),
                ('/cmd_vel', '/cmd_vel'),
                ('/nn/spatial_detections', '/nn/spatial_detections'),
            ],
        ),
    ])

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_pkg = get_package_share_directory('my_robot_bringup')

    rviz_config = LaunchConfiguration('rviz_config')
    declare_rviz = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(bringup_pkg, 'rviz', 'slam_view.rviz'),
        description='Archivo de configuración de RViz para SLAM')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen')

    return LaunchDescription([
        declare_rviz,
        rviz,
    ])

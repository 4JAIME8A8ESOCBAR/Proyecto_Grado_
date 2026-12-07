import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_sim = get_package_share_directory('potential_field_nav_sim')
    pkg_robot = get_package_share_directory('view_robot_pkg')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')

    world_sdf = LaunchConfiguration('world_sdf')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world_sdf': world_sdf}.items(),
    )

    robot_description = Command(
        ['cat ', PathJoinSubstitution([pkg_robot, 'urdf', 'robot_description.urdf'])]
    )

    jsp = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'view_robot_pkg'],
        output='screen',
    )

    nav = Node(
        package='potential_field_nav_sim',
        executable='potential_field_nav_sim',
        parameters=[{
            'potential_field_nav_sim': {
                'ros__parameters': {
                    'k_attractive': 1.0,
                    'k_repulsive': 0.3,
                    'repulsive_range': 0.5,
                    'obstacle_threshold': 0.15,
                    'max_speed': 0.5,
                    'min_speed': 0.05,
                    'max_angular': 1.0,
                    'k_angular': 2.0,
                    'goal_x': 0.0,
                    'goal_y': 1.0,
                    'control_rate_hz': 10.0,
                    'goal_tolerance': 0.2,
                },
            },
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world_sdf',
            default_value=PathJoinSubstitution([pkg_sim, 'worlds', 'potential_field_world.sdf']),
            description='SDF world file used by Gazebo (rectangular obstacles).',
        ),
        gazebo,
        jsp,
        rsp,
        spawn_entity,
        nav,
    ])

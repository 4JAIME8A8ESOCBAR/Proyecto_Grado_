import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bringup_pkg = get_package_share_directory('my_robot_bringup')

    # Parámetros de Nav2 (mapa desde /map del SLAM, odom desde el EKF)
    params_file = os.path.join(bringup_pkg, 'config', 'nav2_params.yaml')

    # Map Server: recibe el mapa /map publicado por slam_toolbox
    nav2_map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[params_file, {'use_sim_time': False}],
        output='screen')

    # Controller Server: recibe el goal (BT) y manda /cmd_vel
    nav2_controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        parameters=[params_file, {'use_sim_time': False}],
        output='screen')

    # Smoother Server
    nav2_smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        parameters=[params_file, {'use_sim_time': False}],
        output='screen')

    # Planner Server: planifica sobre el mapa del SLAM (GridBasedHeuristic)
    nav2_planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        parameters=[params_file, {'use_sim_time': False}],
        output='screen')

    # Behavior Server
    nav2_behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        parameters=[params_file, {'use_sim_time': False}],
        output='screen')

    # BT Navigator: recibe goal (NavigateTo) y ejecuta plan+control
    nav2_bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        parameters=[params_file, {'use_sim_time': False}],
        output='screen')

    # Waypoint Follower
    nav2_waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        parameters=[params_file, {'use_sim_time': False}],
        output='screen')

    # Velocity Smoother
    nav2_velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        parameters=[params_file, {'use_sim_time': False}],
        output='screen')

    # Lifecycle Manager (activa los nodos anteriores)
    nav2_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': [
                'map_server',
                'controller_server',
                'smoother_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
                'waypoint_follower',
                'velocity_smoother',
            ],
        }],
        output='screen')

    return LaunchDescription([
        nav2_map_server,
        nav2_controller_server,
        nav2_smoother_server,
        nav2_planner_server,
        nav2_behavior_server,
        nav2_bt_navigator,
        nav2_waypoint_follower,
        nav2_velocity_smoother,
        nav2_lifecycle_manager,
    ])

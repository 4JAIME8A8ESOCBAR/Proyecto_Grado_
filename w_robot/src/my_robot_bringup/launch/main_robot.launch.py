import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Rutas a paquetes y configuraciones
    pkg_slam = get_package_share_directory('slam_toolbox')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    pkg_gui = get_package_share_directory('my_robot_gui')
    
    rviz_config_file = os.path.join(pkg_gui, 'rviz', 'robot_display.rviz')

    # 1. Driver del Robot / Odometría y Estado
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': '...'}] # Archivo URDF / Xacro
    )

    # 2. Nodo del Sensor de Temperatura / Humedad
    temp_sensor_node = Node(
        package='sensor_drivers',
        executable='dht_node',
        name='dht_sensor_node',
        output='screen'
    )

    # 3. Nodo de Visión Artificial (Detección de Personas)
    vision_node = Node(
        package='vision_processing',
        executable='person_detector',
        name='person_detector_node',
        output='screen'
    )

    # 4. SLAM Toolbox (Mapeo)
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam, 'launch', 'online_async_launch.py')
        )
    )

    # 5. Nav2 (Navegación Autonomous)
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')
        )
    )

    # 6. RViz2 con el Panel Personalizado Integrado
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        temp_sensor_node,
        vision_node,
        slam_launch,
        nav2_launch,
        rviz_node
    ])
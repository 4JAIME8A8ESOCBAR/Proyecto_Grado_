import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_pkg = get_package_share_directory('robot_bringup')
    view_pkg = get_package_share_directory('view_robot_pkg')
    potential_pkg = get_package_share_directory('potential_field_nav')

    # URDF del robot (compartido en el paquete view_robot_pkg)
    urdf_file = os.path.join(view_pkg, 'urdf', 'robot_description.urdf')
    robot_description = Command('cat ' + urdf_file)

    # Parametros del SLAM asíncrono (slam_toolbox)
    slam_params = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_lidar = LaunchConfiguration('start_lidar')
    serial_port = LaunchConfiguration('serial_port')

    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(bringup_pkg, 'config', 'mapper_params_online_async.yaml'),
        description='Archivo de parámetros para slam_toolbox (modo async)')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Usar reloj de simulación')

    declare_start_lidar = DeclareLaunchArgument(
        'start_lidar',
        default_value='true',
        description='Iniciar nodo del RPLIDAR (false si ya está corriendo)')

    declare_serial_port = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/rplidar',
        description='Puerto serial del RPLIDAR (ej. /dev/ttyUSB0)')

    # 1. RPLIDAR A1: publica /scan
    lidar = Node(
        condition=IfCondition(start_lidar),
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        parameters=[{
            'serial_port': serial_port,
            'serial_baudrate': 115200,
            'frame_id': 'laser_Link',
            'angle_compensate': True,
        }],
        output='screen')

    # 2. Robot State Publisher: publica TF del URDF
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': use_sim_time}],
        output='screen')

    # 3. Filtro de Kalman Extendido (EKF): fusiona /odom (odometria por encoders)
    #    + /imu (MPU6050) y publica la odometria corregida para el SLAM.
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[os.path.join(bringup_pkg, 'config', 'ekf.yaml')],
        output='screen')

    # 4. SLAM Toolbox: construye el mapa a partir de /scan y /odom (async)
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'),
                         'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': use_sim_time,
        }.items())

    # 5. Navegacion por Campos de Potencial: /scan + /odom -> /cmd_vel
    #    (mismo law que POTENTIAL_FIELD.md, para el robot fisico con RPLIDAR A1)
    potential_field = Node(
        package='potential_field_nav',
        executable='potential_field_navigator',
        name='potential_field_navigator',
        parameters=[os.path.join(potential_pkg, 'config', 'params.yaml')],
        remappings=[
            ('/scan', '/scan'),
            ('/odom', '/odom'),
            ('/cmd_vel', '/cmd_vel'),
            ('/nn/spatial_detections', '/nn/spatial_detections'),
        ],
        output='screen')

    return LaunchDescription([
        declare_slam_params,
        declare_use_sim_time,
        declare_start_lidar,
        declare_serial_port,
        lidar,
        rsp,
        ekf,
        slam,
        potential_field,
    ])

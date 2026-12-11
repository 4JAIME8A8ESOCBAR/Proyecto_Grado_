import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_pkg = get_package_share_directory('robot_bringup')
    view_pkg = get_package_share_directory('view_robot_pkg')
    potential_pkg = get_package_share_directory('potential_field_nav')

    urdf_file = os.path.join(view_pkg, 'urdf', 'robot_description.urdf')
    robot_description = Command(['cat ', urdf_file])

    slam_params = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_lidar = LaunchConfiguration('start_lidar')
    serial_port = LaunchConfiguration('serial_port')
    start_rviz = LaunchConfiguration('start_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    start_oak = LaunchConfiguration('start_oak')

    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(bringup_pkg, 'config', 'mapper_params_online_async.yaml'),
        description='Archivo de parametros para slam_toolbox (modo async)')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false', description='Usar reloj de simulacion')
    declare_start_lidar = DeclareLaunchArgument(
        'start_lidar', default_value='true', description='Iniciar nodo del RPLIDAR')
    declare_serial_port = DeclareLaunchArgument(
        'serial_port', default_value='/dev/rplidar', description='Puerto serial del RPLIDAR')
    declare_start_rviz = DeclareLaunchArgument(
        'start_rviz', default_value='false',
        description='Iniciar RViz2 (recomendado false en Pi; true en PC)')
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config', default_value=os.path.join(bringup_pkg, 'config', 'slam_nav_person.rviz'),
        description='Ruta a config .rviz')
    declare_start_oak = DeclareLaunchArgument(
        'start_oak', default_value='true',
        description='Iniciar detector de personas OAK-D (requiere paquete oak_d_detect)')
    declare_start_foxglove = DeclareLaunchArgument(
        'start_foxglove', default_value='true',
        description='Iniciar foxglove_bridge (ws://<IP>:8765) para visualizacion en Foxglove')
    declare_foxglove_port = DeclareLaunchArgument(
        'foxglove_port', default_value='8765',
        description='Puerto del Foxglove WebSocket bridge')

    # 1) RPLIDAR A1 -> /scan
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

    # 2) Robot State Publisher (TF del URDF)
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': use_sim_time}],
        output='screen')

    # 3) EKF: fusiona /odom + /imu (ver config/ekf.yaml)
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[os.path.join(bringup_pkg, 'config', 'ekf.yaml')],
        output='screen')

    # 4) SLAM Toolbox (mapeo async)
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'),
                         'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': use_sim_time,
        }.items())

    # 5) Navegacion por Campos de Potencial -> /cmd_vel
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

    foxglove_port = LaunchConfiguration('foxglove_port')
    start_foxglove = LaunchConfiguration('start_foxglove')

    actions = [
        declare_slam_params,
        declare_use_sim_time,
        declare_start_lidar,
        declare_serial_port,
        declare_start_rviz,
        declare_rviz_config,
        declare_start_oak,
        declare_start_foxglove,
        declare_foxglove_port,
        lidar,
        rsp,
        ekf,
        slam,
        potential_field,
    ]

    # 6) Deteccion de personas OAK-D (YOLO en camara + distancia + MarkerArray)
    #    Publica: /oak/nn/detections, /oak/rgb/image_annotated, /oak/person_marker
    try:
        oak_pkg = get_package_share_directory('oak_d_detect')
        oak_params = os.path.join(oak_pkg, 'config', 'params.yaml')
        actions.append(Node(
            condition=IfCondition(start_oak),
            package='oak_d_detect',
            executable='posture_detector',
            name='oak_d_detect',
            parameters=[oak_params],
            output='screen'))
    except Exception:
        actions.append(LogInfo(msg='[slam_nav_person] Paquete oak_d_detect no encontrado; se omite deteccion de personas.'))

    # 7) Foxglove Bridge (para abrir Foxglove y visualizar todo)
    #    Conectar en Foxglove: ws://<IP_DE_LA_PI>:8765
    try:
        get_package_share_directory('foxglove_bridge')
        actions.append(Node(
            condition=IfCondition(start_foxglove),
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{'port': foxglove_port}],
            output='screen'))
    except Exception:
        actions.append(LogInfo(msg='[slam_nav_person] foxglove_bridge no instalado; se omite (instala ros-jazzy-foxglove-bridge).'))

    # 8) RViz2 (opcional; en PC para visualizar mapa + TF + marker de persona)
    actions.append(Node(
        condition=IfCondition(start_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'))

    return LaunchDescription(actions)

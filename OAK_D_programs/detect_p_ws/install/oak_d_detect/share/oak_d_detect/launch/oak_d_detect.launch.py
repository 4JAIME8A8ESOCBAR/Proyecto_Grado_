# =============================================================================
# oak_d_detect.launch.py
# -----------------------------------------------------------------------------
# Lanza UN solo nodo: oak_d_detect/posture_detector.
#
# Ese nodo abre la OAK-D por su cuenta (camara + red en la VPU + estereo), asi
# que NO hay que lanzar tambien depthai_ros_driver_v3: dos procesos no pueden
# ser duenos de la misma OAK-D al mismo tiempo.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('oak_d_detect')
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')

    detector = Node(
        package='oak_d_detect',
        executable='posture_detector',
        name='oak_d_detect',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([detector])

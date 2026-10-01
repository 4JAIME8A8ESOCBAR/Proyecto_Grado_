from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge_node',
            parameters=[{
                'port': 8765,
                'address': '0.0.0.0',              # Escucha en todas las interfaces de red (Wi-Fi/Eth)
                'send_buffer_limit': 10000000,      # Buffer de 10 MB para nubes de puntos y mapa
                'use_sim_time': False,
                'topic_whitelist': ['.*'],          # Permite todos los tópicos por defecto
            }],
            output='screen'
        )
    ])


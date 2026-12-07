from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    # World de simulacion con campos de potencial (paredes, caja y robot)
    world_path = (
        '/home/andres/Documents/Proyecto_G/navegate/nav_p_ws/'
        'src/webots_sim/worlds/potential_field_world.wbt'
    )

    # Ejecuta Webots con el world (el controller dentro del world controla el robot)
    webots_process = ExecuteProcess(
        cmd=['webots', world_path],
        name='webots_process',
        output='screen',
    )

    return LaunchDescription([
        webots_process,
    ])

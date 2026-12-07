import math
import Core
import sim
import sys

sys.path.insert(0, '/home/andres/Documents/Proyecto_G/navegate/nav_p_ws/src/webots_sim')

from webots_sim.navigator import (
    compute_control,
    GOAL_X,
    GOAL_Y,
)

ROBOT_NAME = 'PotentialFieldRobot'
LEFT_WHEEL_NAME = 'left_wheel'
RIGHT_WHEEL_NAME = 'right_wheel'
LIDAR_NAME = 'lidar'

WHEEL_SEPARATION = 0.21  # metros (igual que wheel_separation del URDF de view_robot_pkg)
CONTROL_RATE_HZ = 10.0


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def get_lidar_ranges(clientID, lidar_handle, angle_min, angle_increment, range_min, range_max):
    # Lee los rangos del sensor LiDAR (RPLIDAR A1 / ray) en el mundo de Webots.
    # Devuelve la lista de distancias a tramos del scan.
    ranges = []
    count = int(round((range_max - range_min) / angle_increment)) + 1
    for i in range(count):
        angle = angle_min + i * angle_increment
        # En Webots el valor se obtiene desde el handle del sensor; se usa la
        # API de Webots para leer el rango del rayo en la direccion `angle`.
        value = sim.simxGetLidarRange(clientID, lidar_handle, i, sim.simx_opmode_blocking) \
            if hasattr(sim, 'simxGetLidarRange') else float('inf')
        ranges.append(value)
    return ranges, angle_min, angle_increment


def main():
    sim.simxFinish(-1)
    clientID = sim.simxStart('127.0.0.1', 19997, True, True, 500, 5, [], [])
    if clientID == -1:
        return

    robot_handle = sim.simxGetObject(clientID, ROBOT_NAME, sim.simx_opmode_blocking)
    left_handle = sim.simxGetObject(clientID, LEFT_WHEEL_NAME, sim.simx_opmode_blocking)
    right_handle = sim.simxGetObject(clientID, RIGHT_WHEEL_NAME, sim.simx_opmode_blocking)
    lidar_handle = sim.simxGetObject(clientID, LIDAR_NAME, sim.simx_opmode_blocking)

    timestep = int(1000.0 / CONTROL_RATE_HZ)

    while True:
        # 1. Leer pose del robot (posicion + yaw) desde Webots
        position = sim.simxGetObjectPosition(clientID, robot_handle, -1)
        robot_x = position[0]
        robot_y = position[1]
        yaw = math.atan2(position[3], position[2])

        # 2. Leer scan del lidar
        ranges, angle_min, angle_increment = get_lidar_ranges(
            clientID, lidar_handle, -math.pi, math.pi / 360.0)

        # 3. Calcular control (campos de potencial)
        v, omega = compute_control(
            ranges=ranges,
            angle_min=angle_min,
            angle_increment=angle_increment,
            robot_x=robot_x,
            robot_y=robot_y,
            yaw=yaw,
            goal_x=GOAL_X,
            goal_y=GOAL_Y,
        )

        # 4. Convertir (v, omega) a velocidades rueda diferencial
        #    v_l = v - omega * L / 2, v_r = v + omega * L / 2
        v_left = v - omega * WHEEL_SEPARATION / 2.0
        v_right = v + omega * WHEEL_SEPARATION / 2.0

        # 5. Publicar en las ruedas (accion de Webots)
        if left_handle != -1 and right_handle != -1:
            sim.simxSetJointVelocity(clientID, left_handle, v_left, sim.simx_opmode_blocking)
            sim.simxSetJointVelocity(clientID, right_handle, v_right, sim.simx_opmode_blocking)

        sim.simxStep(clientID, timestep)


if __name__ == '__main__':
    main()

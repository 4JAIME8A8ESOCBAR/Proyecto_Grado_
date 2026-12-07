import math

# ---------------------------------------------------------------------------
# Constantes del campo de potencial (misma lógica que PotentialFieldNavigator
# del paquete `potential_field_nav` / del notebook POTENTIAL_FIELD.ipynb).
# Se mantienen aqui para que el controller de Webots y el nodo fisico compartan
# la misma estrategia de control.
# ---------------------------------------------------------------------------
K_ATTRACTIVE = 1.0
K_REPULSIVE = 0.3
REPULSIVE_RANGE = 0.5
OBSTACLE_THRESHOLD = 0.15
MAX_SPEED = 0.5
MIN_SPEED = 0.05
MAX_ANGULAR = 1.0
K_ANGULAR = 2.0
GOAL_X = 0.0
GOAL_Y = 1.0
GOAL_TOLERANCE = 0.2
CONTROL_RATE_HZ = 10.0


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def compute_control(ranges, angle_min, angle_increment, robot_x, robot_y, yaw,
                    goal_x=GOAL_X, goal_y=GOAL_Y, k_attractive=K_ATTRACTIVE,
                    k_repulsive=K_REPULSIVE, repulsive_range=REPULSIVE_RANGE,
                    obstacle_threshold=OBSTACLE_THRESHOLD, max_speed=MAX_SPEED,
                    min_speed=MIN_SPEED, max_angular=MAX_ANGULAR, k_angular=K_ANGULAR,
                    goal_tolerance=GOAL_TOLERANCE):
    # 1. Fuerza atractiva hacia la meta
    dx = goal_x - robot_x
    dy = goal_y - robot_y
    d_goal = math.hypot(dx, dy)
    if d_goal < 0.01:
        fx_att = fy_att = 0.0
    else:
        magnitude = k_attractive * d_goal
        fx_att = magnitude * (dx / d_goal)
        fy_att = magnitude * (dy / d_goal)

    # 2. Fuerza repulsiva desde los rangos del lidar (ley inversa al cuadrado)
    fx_rep = 0.0
    fy_rep = 0.0
    for i, distance in enumerate(ranges):
        if distance > repulsive_range:
            continue
        angle = angle_min + i * angle_increment
        obs_x = distance * math.cos(angle)
        obs_y = distance * math.sin(angle)
        obs_dist = math.hypot(obs_x, obs_y)
        if obs_dist < 0.01:
            continue
        magnitude = k_repulsive * (1.0 / obs_dist - 1.0 / repulsive_range) / (obs_dist ** 2)
        magnitude = max(0.0, magnitude)
        fx_rep += magnitude * (-obs_x / obs_dist)
        fy_rep += magnitude * (-obs_y / obs_dist)

    # 3. Fuerza neta + control diferencial (v, omega)
    fx = fx_att + fx_rep
    fy = fy_att + fy_rep
    net_magnitude = math.hypot(fx, fy)

    if net_magnitude < 0.01:
        desired_angle = yaw
    else:
        desired_angle = math.atan2(fy, fx)

    omega = k_angular * normalize_angle(desired_angle - yaw)
    omega = max(-max_angular, min(max_angular, omega))

    valid = [d for d in ranges if d > 0.01]
    min_obs = min(valid) if valid else repulsive_range + 1.0
    if min_obs < obstacle_threshold:
        speed_factor = max(0.1, min_obs / obstacle_threshold)
    else:
        speed_factor = 1.0
    v = max_speed * speed_factor
    if net_magnitude < 0.01:
        v = 0.0
    else:
        v = max(min_speed, v)

    return v, omega

#!/usr/bin/env python3
"""Navegacion por Campos de Potencial (Potential Fields) para robot diferencial FISICO.

Integra los topics publicados por el ESP32 (micro-ROS) y la OAK-D:

    /odom              -> nav_msgs/Odometry      (odometria por encoders)
    /scan              -> sensor_msgs/LaserScan (RPLIDAR A1)
    /imu               -> sensor_msgs/Imu        (MPU6050)
    /joint_states      -> sensor_msgs/JointState (encoders de ruedas)
    /temperature       -> sensor_msgs/Temperature (AM2302)
    /humidity          -> sensor_msgs/RelativeHumidity (AM2302)
    /nn/spatial_detections -> depthai_ros_msgs/SpatialDetectionArray (OAK-D: standing/lying + distancia)

    /cmd_vel           <- geometry_msgs/Twist    (control diferencial via campos de potencial)

La logica matematica es la definida en POTENTIAL_FIELD.md:
    F_att = k_att * d_goal
    F_rep = k_rep * (1/d - 1/rho) / d^2      (ley inversa al cuadrado, solo si d < rho)
    F_net = F_att + F_rep
    theta_desired = atan2(F_net_y, F_net_x)
    omega = k_angular * normalize(theta_desired - yaw)
    v = max_speed * speed_factor   (speed_factor por cercania al obstaculo)
"""
import math
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan, Imu, JointState, Temperature, RelativeHumidity
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, String

try:
    from depthai_ros_msgs.msg import SpatialDetectionArray
    HAS_DEPTHAI = True
except ImportError:
    SpatialDetectionArray = None
    HAS_DEPTHAI = False
    import logging
    logging.getLogger('potential_field_navigator').warning(
        'depthai_ros_msgs no disponible: la deteccion de personas (OAK-D) esta deshabilitada')


class PhysicalFieldNavigator(Node):
    def __init__(self):
        super().__init__('potential_field_navigator')

        # ---------------- Parámetros del campo de potencial ----------------
        self.declare_parameter('k_attractive', 1.0)
        self.declare_parameter('k_repulsive', 0.3)
        self.declare_parameter('repulsive_range', 0.5)
        self.declare_parameter('obstacle_threshold', 0.15)
        self.declare_parameter('max_speed', 0.5)
        self.declare_parameter('min_speed', 0.05)
        self.declare_parameter('max_angular', 1.0)
        self.declare_parameter('min_angular', 0.4)
        self.declare_parameter('k_angular', 2.0)
        self.declare_parameter('goal_x', 2.0)
        self.declare_parameter('goal_y', 2.0)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('goal_tolerance', 0.2)

        # ---------------- Exploracion automatica (goals aleatorios crecientes) ----
        self.declare_parameter('auto_explore', False)
        self.declare_parameter('explore_radius_start', 0.8)   # m
        self.declare_parameter('explore_radius_max', 2.5)     # m (2.5 => cubre ~5m x 5m alrededor)
        self.declare_parameter('explore_radius_step', 0.4)    # m
        self.declare_parameter('explore_goal_timeout_s', 25.0)
        self.declare_parameter('explore_min_advance', 0.15)   # m, progreso minimo para no considerar "atascado" 

        # ---------------- Parámetros de seguridad (persona OAK-D) ----------
        self.declare_parameter('person_safety_enabled', True)
        self.declare_parameter('person_distance_threshold', 1.0)  # metros
        self.declare_parameter('person_score_threshold', 0.5)     # confianza minima
        self.declare_parameter('use_imu_yaw', True)               # usar yaw del IMU si esta activo

        self.k_attractive = float(self.get_parameter('k_attractive').value)
        self.k_repulsive = float(self.get_parameter('k_repulsive').value)
        self.repulsive_range = float(self.get_parameter('repulsive_range').value)
        self.obstacle_threshold = float(self.get_parameter('obstacle_threshold').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.min_angular = float(self.get_parameter('min_angular').value)
        self.k_angular = float(self.get_parameter('k_angular').value)
        self.goal_x = float(self.get_parameter('goal_x').value)
        self.goal_y = float(self.get_parameter('goal_y').value)
        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.person_safety_enabled = bool(self.get_parameter('person_safety_enabled').value)
        self.person_distance_threshold = float(self.get_parameter('person_distance_threshold').value)
        self.person_score_threshold = float(self.get_parameter('person_score_threshold').value)
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)

        self.auto_explore = bool(self.get_parameter('auto_explore').value)
        self.explore_radius_start = float(self.get_parameter('explore_radius_start').value)
        self.explore_radius_max = float(self.get_parameter('explore_radius_max').value)
        self.explore_radius_step = float(self.get_parameter('explore_radius_step').value)
        self.explore_goal_timeout_s = float(self.get_parameter('explore_goal_timeout_s').value)
        self.explore_min_advance = float(self.get_parameter('explore_min_advance').value)

        # ---------------- Estado del robot ----------------
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.laser_data = None
        self.imu_yaw = None
        self.joint_state = None
        self.temperature = None
        self.humidity = None
        self.goal_reached = False

        # ---------------- Exploracion automatica ----------------
        self.explore_radius = self.explore_radius_start
        self.explore_goal_start_time = time.time()
        self.explore_last_distance = None
        random.seed()  # nueva semilla en cada ejecucion (reinicio = nuevo patron)
        if self.auto_explore:
            self._set_random_goal(initial=True)

        # ---------------- Estado de la persona (OAK-D) ----------------
        self.person_detected = False
        self.person_distance = 0.0
        self.person_posture = 'none'

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, qos)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, qos)
        self.joint_states_sub = self.create_subscription(JointState, '/joint_states', self.joint_states_callback, qos)
        self.temperature_sub = self.create_subscription(Temperature, '/temperature', self.temperature_callback, qos)
        self.humidity_sub = self.create_subscription(RelativeHumidity, '/humidity', self.humidity_callback, qos)
        self.person_sub = None
        if HAS_DEPTHAI:
            self.person_sub = self.create_subscription(SpatialDetectionArray, '/nn/spatial_detections', self.person_callback, qos)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.person_distance_pub = self.create_publisher(Float32, '/person_distance', 10)
        self.person_status_pub = self.create_publisher(String, '/person_status', 10)

        period = 1.0 / self.control_rate_hz
        self.timer = self.create_timer(period, self.control_loop)

        self.get_logger().info('Nodo potential_field_navigator (físico) iniciado')

    # ---------------- Callbacks ----------------
    def scan_callback(self, msg):
        self.laser_data = msg

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = self.quaternion_to_yaw(q.w, q.x, q.y, q.z)

    def imu_callback(self, msg):
        q = msg.orientation
        if q.w != 0.0 or q.x != 0.0 or q.y != 0.0 or q.z != 0.0:
            self.imu_yaw = self.quaternion_to_yaw(q.w, q.x, q.y, q.z)

    def joint_states_callback(self, msg):
        self.joint_state = msg

    def temperature_callback(self, msg):
        self.temperature = msg.temperature
        self.get_logger().debug(f'Temperatura: {msg.temperature:.2f} °C')

    def humidity_callback(self, msg):
        self.humidity = msg.relative_humidity
        self.get_logger().debug(f'Humedad: {msg.relative_humidity:.2f} %')

    def person_callback(self, msg):
        person_detected = False
        best_distance = float('inf')
        posture = 'none'

        for detection in msg.detections:
            for result in detection.results:
                class_id = str(result.hypothesis.class_id).lower()
                # Acepta: 'person', 'standing', 'lying' (labels del modelo OAK-D)
                is_person = ('person' in class_id) or (class_id in ('standing', 'lying'))
                if not is_person:
                    continue
                if float(result.hypothesis.score) < self.person_score_threshold:
                    continue
                distance = detection.bbox.center.position.z
                if distance is None or distance <= 0.0 or math.isinf(distance) or math.isnan(distance):
                    continue
                person_detected = True
                posture = class_id if class_id in ('standing', 'lying') else 'person'
                if float(distance) < best_distance:
                    best_distance = float(distance)

        if person_detected:
            self.person_detected = True
            self.person_distance = best_distance
            self.person_posture = posture
            self.get_logger().info(f'Persona detectada: postura={posture} distancia={best_distance:.2f} m')
        else:
            self.person_detected = False
            self.person_distance = 0.0
            self.person_posture = 'none'

        # Publicar distancia para observabilidad (RViz/TF/etc.)
        dist_msg = Float32()
        dist_msg.data = float(self.person_distance)
        self.person_distance_pub.publish(dist_msg)

        status_msg = String()
        status_msg.data = self.person_posture if self.person_detected else 'none'
        self.person_status_pub.publish(status_msg)

    # ---------------- Helpers ----------------
    @staticmethod
    def quaternion_to_yaw(w, x, y, z):
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def normalize_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def _set_random_goal(self, initial=False):
        """Elige un goal aleatorio dentro de un radio creciente alrededor del origen (0,0).

        - Empieza pequeno (explore_radius_start) y aumenta hasta explore_radius_max.
        - Cada ejecucion/reinicio comienza desde el radio inicial (no se persiste estado).
        """
        if not initial:
            # Aumentar radio gradualmente para cubrir mas area (hasta ~5m x 5m alrededor)
            self.explore_radius = min(self.explore_radius_max, self.explore_radius + self.explore_radius_step)
        radius = random.uniform(max(0.3, self.explore_radius * 0.5), max(0.3, self.explore_radius))
        angle = random.uniform(-math.pi, math.pi)
        self.goal_x = radius * math.cos(angle)
        self.goal_y = radius * math.sin(angle)
        self.goal_reached = False
        self.explore_goal_start_time = time.time()
        self.explore_last_distance = None
        self.get_logger().info(
            f'[Exploracion] Nuevo goal: x={self.goal_x:.2f} y={self.goal_y:.2f} '
            f'(radio={self.explore_radius:.2f}m, max={self.explore_radius_max:.2f}m)')

    def _maybe_update_explore_goal(self, distance_goal):
        """Si explora automaticamente, cambia goal al llegar o si se agota el tiempo."""
        if not self.auto_explore:
            return
        now = time.time()
        elapsed = now - self.explore_goal_start_time
        if distance_goal < self.goal_tolerance:
            self.get_logger().info('[Exploracion] Meta alcanzada, seleccionando siguiente goal...')
            self._set_random_goal(initial=False)
            return
        # Si no hay progreso suficiente tras timeout, saltar a otro goal
        if self.explore_last_distance is None:
            self.explore_last_distance = distance_goal
        if elapsed >= self.explore_goal_timeout_s:
            progress = self.explore_last_distance - distance_goal
            if progress < self.explore_min_advance:
                self.get_logger().warn(
                    f'[Exploracion] Sin progreso suficiente ({progress:.2f}m en {elapsed:.1f}s). '
                    'Cambiando goal...')
                self._set_random_goal(initial=False)
            else:
                # hubo progreso: extender ventana y seguir
                self.explore_last_distance = distance_goal
                self.explore_goal_start_time = now

    # ---------------- Control ----------------
    def control_loop(self):
        # Seguridad: persona detectada (standing/lying) -> frenar
        if self.person_safety_enabled and self.person_detected:
            if self.person_distance < self.person_distance_threshold:
                self.get_logger().warning(
                    f'Seguridad: persona detectada a {self.person_distance:.2f} m '
                    f'(postura={self.person_posture}) -> frenando')
                self.cmd_pub.publish(Twist())
                return

        if self.laser_data is None or self.laser_data.ranges is None:
            return

        distance_goal = math.hypot(self.goal_x - self.robot_x, self.goal_y - self.robot_y)
        if distance_goal < self.goal_tolerance:
            if self.auto_explore:
                self._maybe_update_explore_goal(distance_goal)
                distance_goal = math.hypot(self.goal_x - self.robot_x, self.goal_y - self.robot_y)
            else:
                self.goal_reached = True
                self.get_logger().info('¡Meta alcanzada!')
                self.cmd_pub.publish(Twist())
                return
        elif self.auto_explore:
            self._maybe_update_explore_goal(distance_goal)
            distance_goal = math.hypot(self.goal_x - self.robot_x, self.goal_y - self.robot_y)

        # 1) Fuerza atractiva
        dx = self.goal_x - self.robot_x
        dy = self.goal_y - self.robot_y
        d_goal = math.hypot(dx, dy)
        if d_goal < 0.01:
            fx_att = fy_att = 0.0
        else:
            magnitude = self.k_attractive * d_goal
            fx_att = magnitude * (dx / d_goal)
            fy_att = magnitude * (dy / d_goal)

        # 2) Fuerza repulsiva (suma de todos los obstaculos dentro de repulsive_range)
        fx_rep = 0.0
        fy_rep = 0.0
        angle_min = self.laser_data.angle_min
        angle_increment = self.laser_data.angle_increment
        range_min = self.laser_data.range_min
        range_max = self.laser_data.range_max
        for i, distance in enumerate(self.laser_data.ranges):
            if distance < range_min or distance > range_max or math.isinf(distance) or math.isnan(distance):
                continue
            if distance > self.repulsive_range:
                continue
            angle = angle_min + i * angle_increment
            obs_x = distance * math.cos(angle)
            obs_y = distance * math.sin(angle)
            obs_dist = math.hypot(obs_x, obs_y)
            if obs_dist < 0.01:
                continue
            magnitude = self.k_repulsive * (1.0 / obs_dist - 1.0 / self.repulsive_range) / (obs_dist ** 2)
            magnitude = max(0.0, magnitude)
            fx_rep += magnitude * (-obs_x / obs_dist)
            fy_rep += magnitude * (-obs_y / obs_dist)

        # 3) Fuerza neta + control
        fx = fx_att + fx_rep
        fy = fy_att + fy_rep
        net_magnitude = math.hypot(fx, fy)

        # yaw: se prefiere el del EKF (fusion de /odom + /imu) o el del IMU segun parametro
        current_yaw = self.imu_yaw if (self.use_imu_yaw and self.imu_yaw is not None) else self.robot_yaw

        valid = []
        front_ranges = []
        front_stop_ranges = []
        left_clearance = 0.0
        right_clearance = 0.0
        left_count = 0
        right_count = 0
        front_half_angle = math.radians(70.0)       # sector frontal amplio (reduccion de velocidad)
        front_stop_angle = math.radians(30.0)       # sector frontal estrecho (frenado de maniobra)
        for i, distance in enumerate(self.laser_data.ranges):
            if distance < range_min or distance > range_max or math.isinf(distance) or math.isnan(distance):
                continue
            valid.append(distance)
            angle = angle_min + i * angle_increment
            # Sector frontal amplio: usado para reducir velocidad
            if -front_half_angle <= angle <= front_half_angle:
                front_ranges.append(distance)
            # Sector frontal estrecho: usado para decidir si hay que detener avance
            if -front_stop_angle <= angle <= front_stop_angle:
                front_stop_ranges.append(distance)
            # Considerar sector frontal-lateral para decidir lado de escape
            if -math.pi / 2 <= angle <= math.pi / 2:
                if angle > 0.0:
                    left_clearance += distance
                    left_count += 1
                elif angle < 0.0:
                    right_clearance += distance
                    right_count += 1
        left_avg = (left_clearance / left_count) if left_count > 0 else 0.0
        right_avg = (right_clearance / right_count) if right_count > 0 else 0.0
        escape_sign = 1.0 if left_avg >= right_avg else -1.0

        twist = Twist()
        if net_magnitude < 0.01:
            # Fuerza neta despreciable (p.ej. obstaculo directo al frente que
            # cancela atraccion y repulsion): usar la direccion de repulsión como
            # fallback para escapar y poder maniobrar.
            rep_mag = math.hypot(fx_rep, fy_rep)
            if rep_mag >= 0.01:
                desired_angle = math.atan2(fy_rep, fx_rep)
            else:
                # Sin direccion clara: girar hacia el lado mas despejado
                desired_angle = self.normalize_angle(current_yaw + escape_sign * (math.pi / 2))
        else:
            desired_angle = math.atan2(fy, fx)

        angle_error = self.normalize_angle(desired_angle - current_yaw)
        omega = self.k_angular * angle_error
        omega = max(-self.max_angular, min(self.max_angular, omega))

        min_obs = min(valid) if valid else self.repulsive_range + 1.0
        min_front = min(front_ranges) if front_ranges else self.repulsive_range + 1.0
        min_front_narrow = min(front_stop_ranges) if front_stop_ranges else self.repulsive_range + 1.0
        if min_front < self.obstacle_threshold:
            speed_factor = max(0.1, min_front / self.obstacle_threshold)
        else:
            speed_factor = 1.0

        # Maniobra de esquive: solo frenar avance si el obstaculo esta DIRECTAMENTE
        # al frente (cono estrecho). Esto evita bloquearse en pasillos donde hay
        # espacio al frente pero paredes cerca a los lados.
        in_maneuver = min_front_narrow < self.repulsive_range
        v = 0.0
        if net_magnitude >= 0.01 and not in_maneuver:
            v = self.max_speed * speed_factor
            v = max(self.min_speed, v)
        else:
            v = 0.0
            # Asegurar giro efectivo durante la maniobra/escape
            if in_maneuver or net_magnitude < 0.01:
                if abs(omega) < self.min_angular:
                    # Si el error angular es casi cero pero estamos bloqueados,
                    # forzar giro hacia el lado mas despejado.
                    turn_sign = escape_sign if abs(angle_error) < 0.05 else (1.0 if angle_error >= 0 else -1.0)
                    omega = turn_sign * self.min_angular
                # No avanzar mientras gira para evitar choque
                v = 0.0

        twist.linear.x = v
        twist.angular.z = max(-self.max_angular, min(self.max_angular, omega))

        # Debug: estado del control
        self.get_logger().debug(
            f'PF: x={self.robot_x:.2f} y={self.robot_y:.2f} yaw={math.degrees(current_yaw):.1f}deg '
            f'd_goal={distance_goal:.2f} Fnet={net_magnitude:.3f} '
            f'min_obs={min_obs:.2f} min_front={min_front:.2f} min_front_narrow={min_front_narrow:.2f} '
            f'v={twist.linear.x:.3f} omega={twist.angular.z:.3f}')

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = PhysicalFieldNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

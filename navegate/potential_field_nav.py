#!/usr/bin/env python3
# Nodo ROS 2 de navegación por campos de potencial para robot diferencial.
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class PotentialFieldNavigator(Node):
    def __init__(self):
        super().__init__('potential_field_navigator')

        # Parámetros
        self.declare_parameter('k_attractive', 1.0)
        self.declare_parameter('k_repulsive', 0.3)
        self.declare_parameter('repulsive_range', 0.5)
        self.declare_parameter('obstacle_threshold', 0.15)
        self.declare_parameter('max_speed', 0.5)
        self.declare_parameter('min_speed', 0.05)
        self.declare_parameter('max_angular', 1.0)
        self.declare_parameter('k_angular', 2.0)
        self.declare_parameter('goal_x', 2.0)
        self.declare_parameter('goal_y', 2.0)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('goal_tolerance', 0.2)

        self.k_attractive = self.get_parameter('k_attractive').value
        self.k_repulsive = self.get_parameter('k_repulsive').value
        self.repulsive_range = self.get_parameter('repulsive_range').value
        self.obstacle_threshold = self.get_parameter('obstacle_threshold').value
        self.max_speed = self.get_parameter('max_speed').value
        self.min_speed = self.get_parameter('min_speed').value
        self.max_angular = self.get_parameter('max_angular').value
        self.k_angular = self.get_parameter('k_angular').value
        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value
        self.control_rate_hz = self.get_parameter('control_rate_hz').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.laser_data = None
        self.goal_reached = False

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, qos)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        period = 1.0 / self.control_rate_hz
        self.timer = self.create_timer(period, self.control_loop)

        self.get_logger().info('Nodo potential_field_navigator iniciado')

    def scan_callback(self, msg):
        self.laser_data = msg

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        # Yaw a partir del cuaternión (sin depender de tf_transformations)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def normalize_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def calculate_attractive_force(self):
        dx = self.goal_x - self.robot_x
        dy = self.goal_y - self.robot_y
        distance = math.hypot(dx, dy)
        if distance < 0.01:
            return 0.0, 0.0
        magnitude = self.k_attractive * distance
        return magnitude * (dx / distance), magnitude * (dy / distance)

    def calculate_repulsive_force(self):
        if self.laser_data is None:
            return 0.0, 0.0
        fx_total = 0.0
        fy_total = 0.0
        angle_min = self.laser_data.angle_min
        angle_increment = self.laser_data.angle_increment
        range_min = self.laser_data.range_min
        range_max = self.laser_data.range_max
        for i, distance in enumerate(self.laser_data.ranges):
            if (distance < range_min or distance > range_max or
                    math.isinf(distance) or math.isnan(distance)):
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
            fx_total += magnitude * (-obs_x / obs_dist)
            fy_total += magnitude * (-obs_y / obs_dist)
        return fx_total, fy_total

    def control_loop(self):
        if self.laser_data is None:
            return
        distance_goal = math.hypot(self.goal_x - self.robot_x, self.goal_y - self.robot_y)
        if distance_goal < self.goal_tolerance:
            self.get_logger().info('¡Meta alcanzada!')
            self.goal_reached = True
            self.cmd_pub.publish(Twist())
            return

        fx_att, fy_att = self.calculate_attractive_force()
        fx_rep, fy_rep = self.calculate_repulsive_force()
        fx = fx_att + fx_rep
        fy = fy_att + fy_rep
        net_magnitude = math.hypot(fx, fy)

        twist = Twist()
        if net_magnitude < 0.01:
            desired_angle = self.robot_yaw
        else:
            desired_angle = math.atan2(fy, fx)

        angle_error = self.normalize_angle(desired_angle - self.robot_yaw)
        omega = self.k_angular * angle_error
        omega = max(-self.max_angular, min(self.max_angular, omega))
        twist.angular.z = omega

        valid = [d for d in self.laser_data.ranges
                 if self.laser_data.range_min <= d <= self.laser_data.range_max
                 and not math.isinf(d) and not math.isnan(d)]
        min_obs = min(valid) if valid else self.repulsive_range + 1.0
        if min_obs < self.obstacle_threshold:
            speed_factor = max(0.1, min_obs / self.obstacle_threshold)
        else:
            speed_factor = 1.0
        v = self.max_speed * speed_factor
        v = max(self.min_speed, v)
        twist.linear.x = v

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = PotentialFieldNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

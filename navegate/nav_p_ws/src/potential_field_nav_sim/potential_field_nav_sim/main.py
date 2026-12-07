import rclpy

from potential_field_nav_sim.navigator import PotentialFieldNavigator


def main(args=None):
    rclpy.init(args=args)
    node = PotentialFieldNavigator()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()

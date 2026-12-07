from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                'ros2', 'bag', 'record',
                '-o', '/home/ubuntu/ros_ws/bags/sesion_auto',
                '/odom', '/odometry/filtered', '/imu', '/tf', '/tf_static',
                '/diagnostics', '/scan', '/map', '/joint_states', '/cmd_vel',
            ],
            output='screen',
        ),
    ])

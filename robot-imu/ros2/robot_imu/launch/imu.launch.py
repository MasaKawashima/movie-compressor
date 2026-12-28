from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('robot_imu'), 'config', 'imu.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/robot_imu'),
        Node(package='robot_imu', executable='imu_node', name='robot_imu', output='screen',
             parameters=[config, {'port': LaunchConfiguration('port')}]),
    ])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')
    baud = LaunchConfiguration('baud_rate')
    rate = LaunchConfiguration('publish_rate_hz')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyTHS1'),
        DeclareLaunchArgument('baud_rate', default_value='500000'),
        DeclareLaunchArgument('publish_rate_hz', default_value='20.0'),
        Node(
            package='hiwonder_bus',
            executable='servo_bus_node',
            name='servo_bus_node',
            parameters=[{
                'port': port,
                'baud_rate': baud,
                'publish_rate_hz': rate,
            }],
        ),
    ])

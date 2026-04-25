from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("remote_ip",       default_value="192.168.1.2"),
        DeclareLaunchArgument("remote_port",     default_value="5000"),
        DeclareLaunchArgument("local_port",      default_value="5001"),
        DeclareLaunchArgument("publish_rate_hz", default_value="10.0"),

        Node(
            package="capra_lora_bridge",
            executable="station_node",
            name="capra_lora_bridge_station",
            output="screen",
            parameters=[{
                "remote_ip":       LaunchConfiguration("remote_ip"),
                "remote_port":     LaunchConfiguration("remote_port"),
                "local_port":      LaunchConfiguration("local_port"),
                "publish_rate_hz": LaunchConfiguration("publish_rate_hz"),
            }],
        ),
    ])

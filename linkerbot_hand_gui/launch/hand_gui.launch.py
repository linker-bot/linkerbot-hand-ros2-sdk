"""Launch one browser gateway, optionally reusing startup driver discovery."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("host", default_value="127.0.0.1"),
            DeclareLaunchArgument("port", default_value="7091"),
            DeclareLaunchArgument("start_drivers", default_value="false"),
            DeclareLaunchArgument("discover", default_value="true"),
            DeclareLaunchArgument("channels", default_value=""),
            DeclareLaunchArgument("config", default_value=""),
            DeclareLaunchArgument("discovery_config", default_value=""),
            DeclareLaunchArgument("output", default_value=""),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("linkerbot_hand_ros"),
                            "launch",
                            "multi_hand.launch.py",
                        ]
                    )
                ),
                condition=IfCondition(LaunchConfiguration("start_drivers")),
                launch_arguments={
                    key: LaunchConfiguration(key)
                    for key in (
                        "discover",
                        "channels",
                        "config",
                        "discovery_config",
                        "output",
                    )
                }.items(),
            ),
            Node(
                package="linkerbot_hand_gui",
                executable="hand_web",
                output="screen",
                arguments=[
                    "--host",
                    LaunchConfiguration("host"),
                    "--port",
                    LaunchConfiguration("port"),
                ],
            ),
        ]
    )

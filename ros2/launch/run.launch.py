from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    dataset_yaml = LaunchConfiguration("dataset_yaml")
    parameters_yaml = LaunchConfiguration("parameters_yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("dataset_yaml"),
            DeclareLaunchArgument(
                "parameters_yaml",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("multi_mapcher"), "config", "parameters", "s2sub.yaml"]
                ),
            ),
            Node(
                package="multi_mapcher",
                executable="multi_mapcher_ros2_node",
                name="multi_mapcher",
                output="screen",
                parameters=[
                    {
                        "dataset_yaml": dataset_yaml,
                        "parameters_yaml": parameters_yaml,
                    }
                ],
            ),
        ]
    )

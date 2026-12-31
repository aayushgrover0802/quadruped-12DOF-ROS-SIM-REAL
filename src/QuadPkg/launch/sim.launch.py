import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("QuadPkg")
    use_sim_time = LaunchConfiguration("use_sim_time")
    urdf_path = LaunchConfiguration("urdf_path")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Follow Isaac Sim's /clock",
        ),
        DeclareLaunchArgument(
            "urdf_path",
            default_value=os.path.join(share, "urdf", "go2", "go2_rezero.urdf"),
            description="Path to the re-zeroed URDF",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(share, "config", "quad_params.yaml"),
            description="Path to robot YAML parameters",
        ),
        Node(
            package="QuadPkg",
            executable="controller",
            name="quad_controller",
            output="screen",
            parameters=[
                params_file,
                {"use_sim_time": use_sim_time, "urdf_path": urdf_path},
            ],
        ),
    ])

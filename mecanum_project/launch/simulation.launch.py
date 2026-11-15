import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDesciption
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDesciptionSource
from launch_ros.actions import Node

def generate_launch_description():
    #find the installed folders for the project and Gazebo packages
    project_share = get_package_share_directory("mecanum_project")
    gazebo_share = get_package_share_directory("ros_gz_sim")
    #find the world and gazebo launch files
    world_file = os.path.join(project_share, "world", "world.sdf")
    gazebo_launch = os.path.join(gazebo_share, "launch", "gz_sim.launch.py")
    #start gazebo
    start_gazebo = IncludeLaunchDescription(
        PythonLaunchDesciptionSource(gazebo_launch),
        launch_arguments={
            "gz_args": f"-r {world_file}", #load the world at world_file
        }.items(),
    )

    start_navigation = Node(
        package="mecanum_project",
        executable="obstacle_avoid",
        name="obstacle_avoid",
        output="screen",
    )

    start_telemetry = Node(
        package="mecanum_project",
        executable="print_value",
        name="print_value",
        output="screen",
    )

    return LaunchDescription([
        start_gazebo,
        start_navigation,
        start_telemetry,
    ])
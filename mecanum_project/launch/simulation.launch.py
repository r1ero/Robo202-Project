import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # Find the installed project and Gazebo folders.
    project_share = get_package_share_directory("mecanum_project")
    gazebo_share = get_package_share_directory("ros_gz_sim")

    # Find the world and robot files.
    world_file = os.path.join(project_share, "worlds", "world.sdf")
    urdf_file = os.path.join(project_share, "urdf", "robot.urdf")

    # Read the URDF for robot_state_publisher and Gazebo's spawn command.
    with open(urdf_file, "r") as file:
        robot_description = file.read()

    # Start Gazebo with the project world.
    gazebo_launch_file = os.path.join(
        gazebo_share, "launch", "gz_sim.launch.py"
    )
    start_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch_file),
        launch_arguments={
            "gz_args": f"-r {world_file}",
        }.items(),
    )

    # Publish the robot description to ROS.
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    # Spawn the robot at the project's starting x and y coordinates.
    spawn_robot_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_mecanum_robot",
        output="screen",
        arguments=[
            "-string",
            robot_description,
            "-name",
            "mecanum_robot",
            "--world",
            "robo_world",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.05",
        ],
    )

    # Bridge drive commands and odometry between ROS and Gazebo.
    ros_gz_bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        arguments=[
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/sonar_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/sonar_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        ],
    )
    # Start the navigation and telemetry nodes.
    obstacle_avoid_node = Node(
        package="mecanum_project",
        executable="obstacle_avoid",
        name="obstacle_avoid",
        output="screen",
    )

    print_value_node = Node(
        package="mecanum_project",
        executable="print_value",
        name="print_value",
        output="screen",
    )

    return LaunchDescription([
        start_gazebo,
        robot_state_publisher_node,
        spawn_robot_node,
        ros_gz_bridge_node,
        obstacle_avoid_node,
        print_value_node,
    ])
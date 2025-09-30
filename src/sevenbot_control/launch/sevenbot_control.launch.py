from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, PathJoinSubstitution
import os
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Declare serial port argument (default can be changed)
    serial_port_arg = DeclareLaunchArgument(
        "serial_port",
        default_value="/dev/ttyS5",
        description="Serial port for SevenBot hardware"
    )

    serial_port = LaunchConfiguration("serial_port")

    # Get paths to config files
    pkg_share = FindPackageShare(package='sevenbot_description').find('sevenbot_description')
    controllers_config_path = PathJoinSubstitution(
        [FindPackageShare("sevenbot_control"), "config", "ros2_controllers.yaml"]
    )
    urdf_path = PathJoinSubstitution(
        [pkg_share, "urdf", "sevenbot.urdf.xacro"]
    )

    # Get the robot description from the URDF
    robot_description = Command(['xacro ', urdf_path])

    # Node for the controller manager
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"robot_description": robot_description}, controllers_config_path],
        output="screen",
    )

    # Node for the robot_state_publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"robot_description": robot_description}],
    )

    # Node for loading the joint_state_broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # Node for loading the joint_trajectory_controller
    joint_trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_trajectory_controller", "--controller-manager", "/controller_manager"],
    )

    # Ensure the joint_trajectory_controller starts after the joint_state_broadcaster
    # This is good practice for controller dependencies
    delay_joint_trajectory_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[joint_trajectory_controller_spawner],
        )
    )

    return LaunchDescription([
        control_node,
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
        delay_joint_trajectory_controller_spawner,
    ])
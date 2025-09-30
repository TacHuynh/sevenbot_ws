

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import xacro

def generate_launch_description():
    # Declare the launch argument for the serial port
    declare_serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyS5',
        description='Serial port for the 7Bot Arm'
    )

    # Get the path to the URDF file
    urdf_file_path = os.path.join(
        get_package_share_directory('sevenbot_description'), # Assumes URDF is in a 'sevenbot_description' package
        'urdf',
        'sevenbot.urdf.xacro'
    )

    # Process the xacro file to generate the robot description
    robot_description_raw = xacro.process_file(urdf_file_path).toxml()

    # Controller manager configuration
    controllers_yaml_path = os.path.join(
        get_package_share_directory('sevenbot_control'),
        'config',
        'sevenbot_controllers.yaml'
    )

    # ros2_control node
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description_raw}, controllers_yaml_path],
        output='screen',
        # arguments=['--ros-args', '--log-level', 'debug']
        arguments=['--ros-args', '--log-level', 'info']
    )

    # Joint state broadcaster
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        # arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager', '--ros-args', '--log-level', 'debug'],
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager', '--ros-args', '--log-level', 'info'],
        output='screen'
    )
    
    # Joint trajectory controller
    joint_trajectory_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        # arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager', '--ros-args', '--log-level', 'debug'],
        arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager', '--ros-args', '--log-level', 'info'],
        output='screen'
    )

    return LaunchDescription([
        declare_serial_port_arg,
        control_node,
        joint_state_broadcaster_spawner,
        joint_trajectory_controller_spawner
    ])




# import os
# from ament_index_python.packages import get_package_share_directory
# from launch import LaunchDescription
# from launch_ros.actions import Node
# from launch.actions import DeclareLaunchArgument
# from launch.substitutions import LaunchConfiguration
# import xacro

# def generate_launch_description():
#     # Declare the launch argument for the serial port
#     declare_serial_port_arg = DeclareLaunchArgument(
#         'serial_port',
#         default_value='/dev/ttyS5',
#         description='Serial port for the 7Bot Arm'
#     )

#     # Get the path to the URDF file
#     urdf_file_path = os.path.join(
#         get_package_share_directory('sevenbot_description'), # Assumes URDF is in a 'sevenbot_description' package
#         'urdf',
#         'sevenbot.urdf.xacro'
#     )

#     # Process the xacro file to generate the robot description
#     robot_description_raw = xacro.process_file(urdf_file_path).toxml()

#     # Controller manager configuration
#     controllers_yaml_path = os.path.join(
#         get_package_share_directory('sevenbot_control'),
#         'config',
#         'sevenbot_controllers.yaml'
#     )

#     # ros2_control node
#     control_node = Node(
#         package='controller_manager',
#         executable='ros2_control_node',
#         parameters=[{'robot_description': robot_description_raw}, controllers_yaml_path],
#         output='screen'
#     )

#     # Joint state broadcaster
#     joint_state_broadcaster_spawner = Node(
#         package='controller_manager',
#         executable='spawner',
#         arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
#         output='screen'
#     )
    
#     # Joint trajectory controller
#     joint_trajectory_controller_spawner = Node(
#         package='controller_manager',
#         executable='spawner',
#         arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager'],
#         output='screen'
#     )

#     return LaunchDescription([
#         declare_serial_port_arg,
#         control_node,
#         joint_state_broadcaster_spawner,
#         joint_trajectory_controller_spawner
#     ])

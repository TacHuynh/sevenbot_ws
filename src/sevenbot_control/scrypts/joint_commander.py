import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import time

def main(args=None):
    rclpy.init(args=args)
    node = Node('joint_commander')
    
    publisher = node.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
    
    # Wait for the publisher to be ready
    while publisher.get_subscription_count() == 0:
        if not rclpy.ok():
            return
        node.get_logger().info('Waiting for subscriber...')
        time.sleep(1)

    node.get_logger().info('Subscriber found! Starting command loop.')

    # Define two different goal positions to cycle between
    goal_positions = [
        [0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2],
        [0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8]
    ]
    
    goal_index = 0
    try:
        while rclpy.ok():
            traj = JointTrajectory()
            traj.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7']
            
            point = JointTrajectoryPoint()
            point.positions = goal_positions[goal_index]
            point.time_from_start = Duration(sec=4)
            
            traj.points.append(point)
            
            publisher.publish(traj)
            node.get_logger().info(f'Publishing goal: {goal_positions[goal_index]}')
            
            # Switch to the other goal for the next iteration
            goal_index = 1 - goal_index
            
            # Wait 5 seconds before sending the next command
            time.sleep(5)

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()





# import rclpy
# from rclpy.node import Node
# from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
# from builtin_interfaces.msg import Duration
# import time

# def main(args=None):
#     rclpy.init(args=args)
#     node = Node('joint_commander')
    
#     publisher = node.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
    
#     # Wait for the publisher to be ready
#     while publisher.get_subscription_count() == 0:
#         if not rclpy.ok():
#             return
#         node.get_logger().info('Waiting for subscriber...')
#         time.sleep(1)

#     node.get_logger().info('Subscriber found! Starting command loop.')

#     # Define two different goal positions to cycle between
#     goal_positions = [
#         [0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2],
#         [0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8]
#     ]
    
#     goal_index = 0
#     try:
#         while rclpy.ok():
#             traj = JointTrajectory()
#             traj.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7']
            
#             point = JointTrajectoryPoint()
#             point.positions = goal_positions[goal_index]
#             point.time_from_start = Duration(sec=4)
            
#             traj.points.append(point)
            
#             publisher.publish(traj)
#             node.get_logger().info(f'Publishing goal: {goal_positions[goal_index]}')
            
#             # Switch to the other goal for the next iteration
#             goal_index = 1 - goal_index
            
#             # Wait 5 seconds before sending the next command
#             time.sleep(5)

#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()


""" ### 3. Revised Debugging Workflow

Please follow these steps in order:

1.  **Build the Updated Code:** Re-build your package to include the changes to the C++ file.
    ```bash
    cd ~/ros2_ws
    colcon build --packages-select sevenbot_control
    source install/setup.bash
    ```

2.  **Launch the Test Environment:** In your **first terminal**, start the main launch file as before.
    ```bash
    ros2 launch sevenbot_control sevenbot_test.launch.py serial_port:=/dev/ttyS5
    ```

3.  **Enable Debug Logging:** In a **second terminal**, set the logger level to DEBUG.
    ```bash
    ros2 logger set /controller_manager debug
    ```
    *(Note: I've simplified the logger name to `/controller_manager` which should also work and is easier to type).*

4.  **Run the Looping Commander:** In a **third terminal**, run the new Python script.
    ```bash
    python3 /path/to/your/scripts/joint_commander.py """




# import rclpy
# from rclpy.node import Node
# from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
# from builtin_interfaces.msg import Duration

# def main(args=None):
#     rclpy.init(args=args)
#     node = Node('joint_commander')
    
#     publisher = node.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
    
#     # Wait for the publisher to be ready
#     while publisher.get_subscription_count() == 0:
#         node.get_logger().info('Waiting for subscriber...')
#         rclpy.spin_once(node, timeout_sec=1.0)

#     traj = JointTrajectory()
#     traj.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7']
    
#     # Define a goal position (e.g., all joints to 0.5 radians)
#     point = JointTrajectoryPoint()
#     point.positions = [0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
#     point.time_from_start = Duration(sec=2)
    
#     traj.points.append(point)
    
#     node.get_logger().info('Publishing joint trajectory command...')
#     publisher.publish(traj)
    
#     # Give it a moment to publish before shutting down
#     rclpy.spin_once(node, timeout_sec=1.0)
    
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()


# ### Step 5: The Debugging Workflow

# Now, follow these steps to build, run, and debug your code.

# 1.  **Check Serial Port Permissions:** Make sure your user has permission to access the serial port (e.g., `/dev/ttyUSB0`). You may need to add your user to the `dialout` group:
#     ```bash
#     sudo usermod -a -G dialout $USER
#     ```
#     You will need to log out and log back in for this change to take effect.

# 2.  **Build Your Package:** Navigate to your ROS 2 workspace and build your `sevenbot_control` package.
#     ```bash
#     cd ~/ros2_ws
#     colcon build --packages-select sevenbot_control
#     source install/setup.bash
#     ```

# 3.  **Launch the Test Environment:** Run the launch file. Make sure the 7Bot is connected to the correct serial port. If it's not `/dev/ttyUSB0`, you can specify it as an argument:
#     ```bash
#     ros2 launch sevenbot_control sevenbot_test.launch.py serial_port:=/dev/ttyS0
#     ```
#     You should see output from the controller manager indicating that the hardware interface was loaded and activated successfully.

# 4.  **Enable Debug Logging:** In a new terminal, use the `rqt_console` tool or the command line to set the logger level for your node to `DEBUG`. This will enable the detailed printouts we added.
#     ```bash
#     ros2 run rqt_console rqt_console
#     # In rqt_console, go to Message -> Logger Level and set the /controller_manager logger to Debug.
    
#     # OR via command line:
#     ros2 logger set /controller_manager.ros2_control_node debug
#     ```

# 5.  **Run the Commander Script:** In another terminal, run the Python script to send a command to the robot.
#     ```bash
#     python3 scripts/joint_commander.py
    

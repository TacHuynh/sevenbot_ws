import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import time
import math

class SevenBotTester(Node):
    def __init__(self):
        super().__init__('sevenbot_hardware_tester')

        self.pub = self.create_publisher(JointTrajectory,
                                         '/joint_trajectory_controller/joint_trajectory', 10)

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        # Dictionary to keep current feedback joint positions by name
        self.current_joint_positions = {}

    def joint_state_callback(self, msg: JointState):
        for name, position in zip(msg.name, msg.position):
            self.current_joint_positions[name] = position

    def wait_for_convergence(self, target_positions, joint_names, tolerance=0.05, timeout=10.0):
        """
        Waits until the robot joint positions converge to the target_positions within tolerance.

        :param target_positions: list of float target joint positions in radians
        :param joint_names: list of joint names corresponding to the positions
        :param tolerance: position tolerance in radians
        :param timeout: max time to wait in seconds
        :return: True if converged, False if timeout
        """
        self.get_logger().info("Waiting for convergence...")
        start_time = time.time()
        while rclpy.ok():
            all_within_tolerance = True
            for joint, target_pos in zip(joint_names, target_positions):
                current_pos = self.current_joint_positions.get(joint, None)
                if current_pos is None:
                    all_within_tolerance = False
                    continue
                if abs(current_pos - target_pos) > tolerance:
                    all_within_tolerance = False
                    break

            if all_within_tolerance:
                self.get_logger().info("Convergence achieved for all joints.")
                return True

            if time.time() - start_time > timeout:
                self.get_logger().warn("Timeout waiting for convergence.")
                return False

            time.sleep(0.05)  # Sleep a bit before next check

    def run_test_sequence(self):
        joint_names = [f'joint{i+1}' for i in range(7)]
        poses_deg = [
            [45, 115, 65, 90, 90, 90, 80],
            [135, 115, 65, 90, 90, 90, 80],
            [45, 135, 65, 90, 90, 90, 80],
            [135, 135, 65, 90, 90, 90, 80],
            [0, 180, 90, 0, 180, 90, 45],
            [20, 20, 20, 20, 20, 20, 20]
        ]

        poses_rad = [[math.radians(v) for v in pose] for pose in poses_deg]

        for pose in poses_rad:
            traj = JointTrajectory()
            traj.joint_names = joint_names
            point = JointTrajectoryPoint()
            point.positions = pose
            point.time_from_start.sec = 4  # 4 seconds duration per move
            traj.points.append(point)

            self.get_logger().info(f"Publishing pose: {[round(p,3) for p in pose]}")
            self.pub.publish(traj)

            # Wait for convergence before next command
            converged = self.wait_for_convergence(pose, joint_names, tolerance=0.05, timeout=15.0)
            if not converged:
                self.get_logger().warn(f"Pose {pose} did not converge within timeout, continuing test.")
            time.sleep(1)  # Optional small delay before next

def main(args=None):
    rclpy.init(args=args)
    tester = SevenBotTester()
    try:
        tester.run_test_sequence()
    except KeyboardInterrupt:
        tester.get_logger().info("Test interrupted by user.")
    finally:
        tester.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()







# import rclpy
# from rclpy.node import Node
# from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
# from std_srvs.srv import SetBool # If you expose status services
# import time

# def main(args=None):
#     rclpy.init(args=args)
#     node = Node('sevenbot_hardware_tester')

#     pub = node.create_publisher(JointTrajectory,
#                                 '/joint_trajectory_controller/joint_trajectory', 10)
    
#     # Optionally, create service proxy for status changes (if available)
#     # status_srv = node.create_client(SetBool, '/sevenbot/set_status')
#     # while not status_srv.wait_for_service(timeout_sec=1.0): pass

#     joint_names = [f'joint{i+1}' for i in range(7)]
#     poses = [
#         [45, 115, 65, 90, 90, 90, 80],
#         [135, 115, 65, 90, 90, 90, 80],
#         [45, 135, 65, 90, 90, 90, 80],
#         [135, 135, 65, 90, 90, 90, 80],
#         [0, 180, 90, 0, 180, 90, 45],
#         [20, 20, 20, 20, 20, 20, 20]
#     ]
#     # Convert to radians for ROS
#     poses_rad = [[v * 3.141592653589793 / 180.0 for v in pose] for pose in poses]

#     try:
#         for pose in poses_rad:
#             traj = JointTrajectory()
#             traj.joint_names = joint_names
#             point = JointTrajectoryPoint()
#             point.positions = pose
#             point.time_from_start.sec = 4  # Take 4 seconds for each move
#             traj.points.append(point)
#             node.get_logger().info(f"Publishing pose: {pose}")
#             pub.publish(traj)
#             time.sleep(5)
#             # Optionally, wait for feedback/convergence via custom service/topic

#         # Optionally, toggle status modes if you have a service:
#         # for status in [0, 1, 2]:
#         #     req = SetBool.Request()
#         #     req.data = bool(status)
#         #     future = status_srv.call_async(req)
#         #     rclpy.spin_until_future_complete(node, future)
#         #     node.get_logger().info(f"Set status result: {future.result().success}")

#         # After movement, read out joint states for confirmation
#         node.get_logger().info("Test poses completed. Use 'ros2 topic echo /joint_states' to confirm feedback.")

#     except Exception as e:
#         node.get_logger().error(f"Exception: {e}")
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()

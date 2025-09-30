from Arm7BotLegacy import Arm7BotLegacy, PVector
import time

PORT_NAME = "/dev/ttyS5"  # Set to your actual port

def run_tests():
    arm = Arm7BotLegacy(PORT_NAME)
    try:
        # 1. Test force status modes
        for status in [0, 1, 2]:
            print(f"Testing setStatus({status})")
            arm.setStatus(status)
            time.sleep(2)

        # 2. Test different speed configurations
        default_speeds = [50, 50, 50, 200, 200, 200, 200]
        reduced_speeds = [25, 25, 25, 100, 100, 100, 100]
        print("Testing setSpeed (default and reduced)")
        arm.setSpeed(default_speeds)
        arm.setSpeed(reduced_speeds, [False, True, False, True, True, False, True])
        time.sleep(1)

        # 3. Test joint angle setting and pose convergence
        angles_1 = [45, 115, 65, 90, 90, 90, 80]
        angles_2 = [135, 115, 65, 90, 90, 90, 80]
        print("Testing setAngles (two test poses)")
        arm.setAngles(angles_1)
        arm.waitForConverge(timeout=10)
        arm.setAngles(angles_2)
        arm.waitForConverge(timeout=10)

        # 4. Test inverse kinematics (setIK6)
        print("Testing setIK6 (two poses)")
        arm.setIK6(PVector(-100, 250, 50), PVector(0, 0, -1), PVector(1, 0, 0), 10)
        time.sleep(1.5)
        arm.setIK6(PVector(0, 250, 150), PVector(0, 1, 0), PVector(1, 0, 0), 55)
        time.sleep(1.5)

        # 5. Test reading joint positions
        print("Testing getAngles (10 iterations)")
        arm.setStatus(2) # Protection mode
        for _ in range(10):
            time.sleep(0.3)
            poses = arm.getAngles()
            print("Pose Angles:", ["{:.2f}".format(p) for p in poses])

        # 6. Test reading force feedback
        print("Testing getForces (10 iterations)")
        arm.setStatus(1) # Normal mode
        time.sleep(2)
        for _ in range(10):
            time.sleep(0.3)
            forces = arm.getForces()
            print("Forces:", forces)

        # Additional edge cases (optional)
        print("Testing setAngles (boundary angles)")
        arm.setAngles([0, 180, 90, 0, 180, 90, 45])
        arm.waitForConverge(timeout=15)
        print("Testing setSpeed (max speeds)")
        arm.setSpeed([250]*7)
        time.sleep(1)
        arm.setStatus(2) # Return to protection
        
        print("All Arm7BotLegacy methods tested.")

    except Exception as e:
        print(f"Error during tests: {e}")
    finally:
        arm.close()

if __name__ == "__main__":
    run_tests()




# from Arm7BotLegacy import Arm7BotLegacy
# import time

# PORT_NAME = "/dev/ttyS5"  # Adjust to your hardware

# goal_positions = [
#     [0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2],    # Example positions; match to your robot's joint limits
#     [0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8]
# ]

# def test_arm_goals(port_name, goal_positions, cycles=6):
#     arm = Arm7BotLegacy(port_name)
#     try:
#         for idx in range(cycles):
#             goals = goal_positions[idx % len(goal_positions)]
#             # Convert normalized positions (if needed) to your hardware degree range
#             degrees = [g * 180 for g in goals]
#             print(f"Setting angles: {degrees}")
#             arm.setAngles(degrees)
#             arm.waitForConverge(timeout=15.0)
#             time.sleep(5)  # Hold pose for verification
#     finally:
#         arm.close()

# if __name__ == "__main__":
#     test_arm_goals(PORT_NAME, goal_positions)

# Arm7BotLegacy.py

import serial
import serial.tools.list_ports
import time
import threading
import math

# --- Configuration ---
BAUD_RATE = 115200
SERVO_NUM = 7

# --- Helper Class for Vector Math (from original script) ---
class PVector:
    """A simple 3D vector class to replicate Processing's PVector."""
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z

    def normalize(self):
        """Normalizes the vector to a length of 1."""
        mag = math.sqrt(self.x**2 + self.y**2 + self.z**2)
        if mag != 0:
            self.x /= mag
            self.y /= mag
            self.z /= mag
        return self

    def mult(self, n):
        """Multiplies the vector by a scalar."""
        self.x *= n
        self.y *= n
        self.z *= n
        return self
        
    def __repr__(self):
        return f"PVector(x={self.x}, y={self.y}, z={self.z})"

# --- Helper Function (from original script) ---
def constrain(val, min_val, max_val):
    """Constrains a value to be within a range."""
    return max(min_val, min(val, max_val))

# ============================================================================
#  The Adapted 7Bot Legacy Class
# ============================================================================

class Arm7BotLegacy:
    """
    This class provides an object-oriented interface for the 7Bot Arm using
    the older, "Processing-style" firmware protocol. It uses 0xFE command
    headers and an asynchronous reader thread to handle communication.
    """

    def __init__(self, port_name):
        """
        Initializes the connection to the 7Bot Arm and starts the
        background reader thread.
        """
        self.port = None
        self.port_name = port_name
        
        # --- Shared State Variables ---
        self.posD = [0.0] * SERVO_NUM
        self.force = [0] * SERVO_NUM
        self.is_all_converge = False
        self.data_lock = threading.Lock()
        self.reader_thread_running = False

        try:
            self.port = serial.Serial(self.port_name, BAUD_RATE, timeout=1)
            print(f"Successfully opened port {self.port_name} at {BAUD_RATE} baud.")
            
            # --- Start the reader thread ---
            self.reader_thread_running = True
            self.reader_thread = threading.Thread(target=self._serial_reader_thread_func, daemon=True)
            self.reader_thread.start()
            print("Serial reader thread started.")
            
            # Allow time for the 7Bot to initialize
            print("Waiting for 7Bot to wake up...")
            time.sleep(2)

        except serial.SerialException as e:
            print(f"Error opening serial port: {e}")
            raise

    def close(self):
        """
        Stops the reader thread and closes the serial connection.
        """
        if self.reader_thread_running:
            print("Stopping reader thread...")
            self.reader_thread_running = False
            self.reader_thread.join() # Wait for the thread to finish
        
        if self.port and self.port.is_open:
            try:
                # Put arm in a safe state before closing
                self.setStatus(2) # Protection mode
            except Exception as e:
                print(f"Could not set protection mode on close: {e}")
            self.port.close()
            print("Serial port closed.")

    def setStatus(self, status):
        """
        Sets motor force status.
        Args:
            status (int): 0 for forceless, 1 for normal servo, 2 for protection.
        """
        print(f"Setting force status to: {status}")
        # Command: 0xF5
        self.port.write(bytearray([0xFE, 0xF5, status & 0x7F]))

    def setSpeed(self, speeds, fluent_enables=None):
        """
        Sets motion fluency & speeds for all servos.
        Args:
            speeds (list): A list of 7 speed values (0-250 -> 0-25).
            fluent_enables (list, optional): A list of 7 booleans for fluency.
                                             Defaults to all True.
        """
        if fluent_enables is None:
            fluent_enables = [True] * SERVO_NUM
            
        print(f"Setting speeds to: {speeds}")
        send_data = []
        for i in range(SERVO_NUM):
            data = int(constrain(speeds[i], 0, 250) / 10)
            if fluent_enables[i]:
                data += 64
            send_data.append(data & 0x7F)
        
        # Command: 0xF7
        self.port.write(bytearray([0xFE, 0xF7] + send_data))

    def setAngles(self, servo_angles):
        """
        Sets the target angles for all 7 servos.
        Args:
            servo_angles (list): A list of 7 angle values (degrees).
        """
        print(f"Setting servo angles to: {servo_angles}")
        with self.data_lock:
            self.is_all_converge = False
        
        send_data_bytes = []
        for i in range(SERVO_NUM):
            # Scale and pack angle into two 7-bit bytes
            send_val = int(servo_angles[i] * 50 / 9)
            send_data_bytes.append((send_val // 128) & 0x7F)
            send_data_bytes.append(send_val & 0x7F)
            
        # Command: 0xF9
        self.port.write(bytearray([0xFE, 0xF9] + send_data_bytes))

    def setIK6(self, j6, vec56, vec67, theta6):
        """
        Sets the arm position using Inverse Kinematics (6-axis mode).
        Args:
            j6 (PVector): Target coordinates (x, y, z) in mm.
            vec56 (PVector): Direction vector from joint 5 to 6.
            vec67 (PVector): Direction vector from joint 6 to 7 (end-effector).
            theta6 (float): Roll angle of the wrist in degrees.
        """
        print(f"Setting IK6: j6={j6}, theta6={theta6}")
        with self.data_lock:
            self.is_all_converge = False

        # --- Process and constrain data ---
        j6_c = PVector(constrain(j6.x, -500, 500), constrain(j6.y, -500, 500), constrain(j6.z, -500, 500))
        vec56_c = vec56.normalize().mult(500)
        vec67_c = vec67.normalize().mult(500)

        send_data = [0] * 10
        send_data[0] = int(abs(j6_c.x)) + (1024 if j6_c.x < 0 else 0)
        send_data[1] = int(abs(j6_c.y)) + (1024 if j6_c.y < 0 else 0)
        send_data[2] = int(abs(j6_c.z)) + (1024 if j6_c.z < 0 else 0)
        send_data[3] = int(abs(vec56_c.x)) + (1024 if vec56_c.x < 0 else 0)
        send_data[4] = int(abs(vec56_c.y)) + (1024 if vec56_c.y < 0 else 0)
        send_data[5] = int(abs(vec56_c.z)) + (1024 if vec56_c.z < 0 else 0)
        send_data[6] = int(abs(vec67_c.x)) + (1024 if vec67_c.x < 0 else 0)
        send_data[7] = int(abs(vec67_c.y)) + (1024 if vec67_c.y < 0 else 0)
        send_data[8] = int(abs(vec67_c.z)) + (1024 if vec67_c.z < 0 else 0)
        send_data[9] = int(theta6 * 50 / 9)

        # --- Pack data into 7-bit bytes ---
        send_data_bytes = []
        for val in send_data:
            send_data_bytes.append((val // 128) & 0x7F)
            send_data_bytes.append(val & 0x7F)
        
        # Command: 0xFA
        self.port.write(bytearray([0xFE, 0xFA] + send_data_bytes))

    def getAngles(self):
        """Returns the last known angles of the servos."""
        with self.data_lock:
            return list(self.posD) # Return a copy

    def getForces(self):
        """Returns the last known force values of the servos."""
        with self.data_lock:
            return list(self.force) # Return a copy
            
    def waitForConverge(self, timeout=10.0):
        """
        Waits until the robot reports that the motion is complete
        or until the timeout is reached.
        """
        start_time = time.time()
        while not self.is_all_converge:
            if time.time() - start_time > timeout:
                print("Warning: Timed out waiting for convergence.")
                break
            time.sleep(0.1)
        print("Motion converged.")

    def _serial_reader_thread_func(self):
        """
        (Internal) This function runs in a separate thread and continuously
        reads data from the serial port, updating the arm's state.
        """
        data_buf = []
        begin_flag = False
        instruction = 0
        cnt = 0

        while self.reader_thread_running:
            try:
                if self.port and self.port.in_waiting > 0:
                    rx_buf = int.from_bytes(self.port.read(1), 'big')

                    if not begin_flag:
                        if rx_buf == 0xFE:
                            begin_flag = True
                            instruction = 0
                            cnt = 0
                            data_buf = []
                    else:
                        if instruction == 0:
                            instruction = rx_buf - 240
                        elif instruction == 9: # Corresponds to 0xF9
                            data_buf.append(rx_buf)
                            cnt += 1
                            if cnt >= SERVO_NUM * 2 + 1:
                                with self.data_lock:
                                    # Parse position and force data
                                    for i in range(SERVO_NUM):
                                        pos_code = data_buf[i * 2] * 128 + data_buf[i * 2 + 1]
                                        current_force = (pos_code % 16384) // 1024
                                        if (pos_code // 16384) > 0: current_force = -current_force
                                        self.force[i] = current_force
                                        self.posD[i] = (pos_code % 1024) * 9 / 50.0
                                    
                                    # Check convergence status
                                    self.is_all_converge = (data_buf[SERVO_NUM * 2] == 1)
                                
                                begin_flag = False
                        else: # Unknown instruction
                            begin_flag = False
            except Exception as e:
                print(f"Error in serial reader thread: {e}")
                break
            time.sleep(0.001)

# ============================================================================
#  EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    # IMPORTANT: Change this to the correct serial port for your device.
    # PORT_NAME = "/dev/ttyUSB0" 
    PORT_NAME = "/dev/ttyS5" 

    arm = None
    try:
        # Find and connect to the arm
        print("Available serial ports:")
        ports = serial.tools.list_ports.comports()
        for port, desc, hwid in sorted(ports):
            print(f"- {port}: {desc} [{hwid}]")
        
        if not any(p.device == PORT_NAME for p in ports):
             print(f"\nERROR: Port '{PORT_NAME}' not found.")
        else:
            arm = Arm7BotLegacy(PORT_NAME)

            # --- Execute Command Sequence ---
            print("\n--- 1. Changing force status ---")
            arm.setStatus(0); time.sleep(5)  # Forceless
            arm.setStatus(1); time.sleep(2)  # Normal servo
            arm.setStatus(2); time.sleep(5)  # Protection

            print("\n--- 2. Speed & pose setting ---")
            arm.setStatus(1)
            arm.setSpeed([50, 50, 50, 200, 200, 200, 200])
            
            arm.setAngles([45, 115, 65, 90, 90, 90, 80])
            arm.waitForConverge()
            
            arm.setAngles([135, 115, 65, 90, 90, 90, 80])
            arm.waitForConverge()
            
            arm.setSpeed([150, 150, 150, 200, 200, 200, 200])
            
            arm.setAngles([45, 135, 65, 90, 90, 90, 80])
            arm.waitForConverge()
            
            arm.setAngles([135, 135, 65, 90, 90, 90, 80])
            arm.waitForConverge()
            
            print("\n--- 3. IK setting ---")
            arm.setIK6(PVector(-100, 250, 50), PVector(0, 0, -1), PVector(1, 0, 0), 10)
            time.sleep(1.5)
            
            arm.setIK6(PVector(0, 250, 150), PVector(0, 1, 0), PVector(1, 0, 0), 55)
            time.sleep(1.5)
            
            print("\n--- 4. Receiving and printing pose ---")
            arm.setStatus(2) # Protection mode
            for _ in range(10):
                time.sleep(0.3)
                poses = arm.getAngles()
                pos_formatted = [f"{p:.2f}" for p in poses]
                print(f"Detect Poses: {pos_formatted}")
                
            print("\n--- 5. Receiving and printing force ---")
            arm.setStatus(1) # Normal servo mode
            time.sleep(2)
            for _ in range(15):
                time.sleep(0.3)
                forces = arm.getForces()
                print(f"Detect Forces: {forces}")
                
            print("\n--- The End ---")

    except KeyboardInterrupt:
        print("\nProgram interrupted by user.")
    except Exception as e:
        print(f"An error occurred: {e}")
    finally:
        if arm:
            arm.close()
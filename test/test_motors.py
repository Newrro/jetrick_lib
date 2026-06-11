#!/usr/bin/env python3
"""
Motor Driver Verification Script — Arjuna M1 AMR
Allows interactive keyboard control of motors and displays encoder feedback.

Author: Newrro Technologies LLP & Antigravity
"""
import sys
import select
import tty
import termios
import time
import rclpy
from rclpy.node import Node
from jetrick_py import Motors

# Teleop settings
settings = termios.tcgetattr(sys.stdin)

msg = """
Control Arjuna M1 AMR!
---------------------------
Moving around (hold key to keep moving, release to stop):
   w
a     d
   s

w/s   : move forward / backward
a/d   : turn left / right
,/.   : strafe left / right (Mecanum only)
x     : stop all movement

r     : reset encoder ticks
e     : trigger EMERGENCY STOP
q     : quit verification script

u/j   : increase/decrease linear speed limit by 0.05 m/s
i/k   : increase/decrease angular speed limit by 0.1 rad/s
---------------------------
"""

def get_key():
    rlist, _, _ = select.select([sys.stdin], [], [], 0.05)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    return key


class MotorTestNode(Node):
    def __init__(self, drive_mode='auto'):
        super().__init__('jetrick_motor_verification_node')
        
        # Initialize Motors with default settings (bus=7, front=0x09, back=0x08)
        self.motors = Motors(
            self,
            i2c_bus=7,
            front_addr=0x09,
            back_addr=0x08,
            wheel_base=0.4,
            wheel_radius=0.065,
            max_pwm=255,
            min_pwm=80,
            max_linear=0.5,
            max_angular=1.0,
            feedback_rate=20.0,
            cmd_timeout=0.5,
            drive_mode=drive_mode
        )
        self.get_logger().info("Jetrick Motors interface successfully initialized!")


def main(args=None):
    # Parse command line argument for drive mode
    import argparse
    parser = argparse.ArgumentParser(description="Motor Driver Verification Script")
    parser.add_argument('--mode', type=str, choices=['differential', 'mecanum', 'auto'], default='auto',
                        help="Drive kinematics mode (differential, mecanum, or auto)")
    parsed_args, unknown = parser.parse_known_args()

    # Disable ECHO and ICANON so keypresses don't clutter the terminal
    new_settings = termios.tcgetattr(sys.stdin)
    new_settings[3] = new_settings[3] & ~termios.ECHO & ~termios.ICANON
    termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, new_settings)

    import threading
    rclpy.init(args=args)
    node = MotorTestNode(drive_mode=parsed_args.mode)

    # Spin ROS 2 executor in a background thread to prevent callback starvation
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Target speeds
    linear_x = 0.0
    linear_y = 0.0
    angular_z = 0.0
    
    # Speed limits
    max_linear_x = 0.20 # default 0.2 m/s
    max_angular_z = 0.5 # default 0.5 rad/s

    last_key_time = time.time()
    status_msg = "Ready."

    print(msg)

    try:
        while rclpy.ok():
            key = get_key()
            if key:
                last_key_time = time.time()
                
            if key == 'w':
                linear_x = max_linear_x
                linear_y = 0.0
                angular_z = 0.0
            elif key == 's':
                linear_x = -max_linear_x
                linear_y = 0.0
                angular_z = 0.0
            elif key == 'a':
                angular_z = max_angular_z
                linear_x = 0.0
                linear_y = 0.0
            elif key == 'd':
                angular_z = -max_angular_z
                linear_x = 0.0
                linear_y = 0.0
            elif key == ',':
                linear_y = max_linear_x # Strafe left (positive Y)
                linear_x = 0.0
                angular_z = 0.0
            elif key == '.':
                linear_y = -max_linear_x # Strafe right (negative Y)
                linear_x = 0.0
                angular_z = 0.0
            elif key == 'x' or key == ' ':
                linear_x = 0.0
                linear_y = 0.0
                angular_z = 0.0
            elif key == 'u':
                max_linear_x = min(max_linear_x + 0.05, 0.5)
                status_msg = f"Linear speed limit increased to {max_linear_x:.2f} m/s"
            elif key == 'j':
                max_linear_x = max(max_linear_x - 0.05, 0.05)
                status_msg = f"Linear speed limit decreased to {max_linear_x:.2f} m/s"
            elif key == 'i':
                max_angular_z = min(max_angular_z + 0.1, 1.0)
                status_msg = f"Angular speed limit increased to {max_angular_z:.2f} rad/s"
            elif key == 'k':
                max_angular_z = max(max_angular_z - 0.1, 0.1)
                status_msg = f"Angular speed limit decreased to {max_angular_z:.2f} rad/s"
            elif key == 'r':
                node.motors.reset_encoders()
                status_msg = "Encoders reset requested."
            elif key == 'e':
                linear_x = 0.0
                linear_y = 0.0
                angular_z = 0.0
                node.motors.emergency_stop()
                status_msg = "EMERGENCY STOP TRIGGERED."
            elif key == 'q':
                break

            # Continuously send velocity to prevent node timeout
            node.motors.set_velocity(linear_x, linear_y, angular_z)

            # Print feedback
            ticks = node.motors.get_latest_ticks()
            currents = node.motors.get_latest_currents()
            
            print(
                f"\rStatus: {status_msg:<60}\n"
                f"Limits: Lin: {max_linear_x:.2f} m/s, Ang: {max_angular_z:.2f} rad/s | Mode: {parsed_args.mode.upper()} | Cmd: X: {linear_x:.2f}, Y: {linear_y:.2f}, Z: {angular_z:.2f}\n"
                f"Ticks: FL: {ticks['FL']:8d} | FR: {ticks['FR']:8d} | BL: {ticks['BL']:8d} | BR: {ticks['BR']:8d}\n"
                f"Amps:  FL: {currents['FL']:5.2f} A | FR: {currents['FR']:5.2f} A | BL: {currents['BL']:5.2f} A | BR: {currents['BR']:5.2f} A",
                end="\033[3A\r"
            )
            time.sleep(0.05)


    except Exception as e:
        print(f"\nError in teleop: {e}")
    finally:
        # Move cursor to end of print block to prevent overwriting telemetry
        print("\n\n\n\n")
        # Stop the robot on exit
        try:
            node.motors.set_velocity(0.0, 0.0, 0.0)
        except:
            pass
        
        # Restore terminal settings
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, settings)
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        print("Verification script finished.")



if __name__ == '__main__':
    main()

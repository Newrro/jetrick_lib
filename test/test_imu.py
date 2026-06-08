#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from jetrick_py.sensors import IMU
import time

class RobotTestNode(Node):
    def __init__(self):
        super().__init__('jetrick_verification_node')
        self.imu = IMU(ros_node=self, model="bno055", bus=7, address="0x28")
        self.get_logger().info("Jetrick IMU interface successfully initialized!")

def main(args=None):
    rclpy.init(args=args)
    node = RobotTestNode()
    
    print("\n--- Streaming Live BNO055 Telemetry (Press Ctrl+C to Stop) ---")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            
            accel = node.imu.get_accel()
            orientation = node.imu.get_orientation()
            
            print(f"Accel: X:{accel[0]:6.2f} Y:{accel[1]:6.2f} Z:{accel[2]:6.2f} | "
                  f"Quat: W:{orientation[0]:.2f} X:{orientation[1]:.2f} Y:{orientation[2]:.2f} Z:{orientation[3]:.2f}", 
                  end="\r")
            
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nShutting down verification script...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
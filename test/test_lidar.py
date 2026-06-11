#!/usr/bin/env python3
"""
LiDAR Telemetry Verification Script
Verifies that the RPLidar C1 driver node starts and streams LaserScan telemetry.
Supports choosing different models (c1, a1, s1) via CLI.
"""
import rclpy
from rclpy.node import Node
import time
import threading
import argparse
from jetrick_py import LIDAR

class LidarTestNode(Node):
    def __init__(self, model, port, baud_rate):
        super().__init__('lidar_test_node')
        # Initialize the LIDAR wrapper (launches local C++ driver node)
        self.lidar = LIDAR(self, model=model, port=port, baud_rate=baud_rate, frame_id="laser_frame")

def main():
    parser = argparse.ArgumentParser(description="Jetrick LiDAR Telemetry Monitor")
    parser.add_argument("--model", type=str, default="c1", help="LiDAR model: c1, a1, s1 (default: c1)")
    parser.add_argument("--port", type=str, default="/dev/ttyUSB0", help="Serial port (default: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=None, help="Baud rate (default: auto-mapped based on model)")
    args = parser.parse_args()

    rclpy.init()
    node = LidarTestNode(model=args.model, port=args.port, baud_rate=args.baud)
    
    # Spin ROS 2 in a background thread to receive callbacks
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    
    print("\n==================================================")
    print(f"      Jetrick RPLidar {args.model.upper()} Telemetry Monitor        ")
    print("==================================================")
    print("Initializing LiDAR... (Waiting for scan data stream)\n")
    
    try:
        # Wait up to 5 seconds for the first scan to arrive
        start_time = time.time()
        while node.lidar.get_latest_scan() is None:
            if time.time() - start_time > 5.0:
                print("[WARNING] Still waiting for first scan to arrive. Is hardware connected?")
                start_time = time.time()  # reset print interval
            time.sleep(0.5)
            
        print("Success! Scan data stream detected.")
        print("Press Ctrl+C to exit.\n")
        
        while rclpy.ok():
            scan = node.lidar.get_latest_scan()
            if scan is not None:
                num_beams = len(scan.ranges)
                mid_index = num_beams // 2
                mid_range = scan.ranges[mid_index] if mid_index < num_beams else float('nan')
                
                # Calculate simple stats
                valid_ranges = [r for r in scan.ranges if scan.range_min <= r <= scan.range_max]
                avg_range = sum(valid_ranges) / len(valid_ranges) if valid_ranges else float('nan')
                
                print(f" Beams: {num_beams:3d} | Center Beam: {mid_range:5.3f}m | Avg Distance: {avg_range:5.3f}m | Status: Active", end='\r')
            time.sleep(0.2)
            
    except KeyboardInterrupt:
        print("\n\nExiting telemetry monitor...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

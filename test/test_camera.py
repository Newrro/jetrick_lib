#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from jetrick_py.sensors import Camera
import time

class CameraTestNode(Node):
    def __init__(self):
        super().__init__('jetrick_camera_verification_node')
        # Initialize camera with ALL outputs enabled
        # Also enable IR projectors at a safe test setting (e.g. 50mA dot, 100mA flood)
        self.camera = Camera(
            self,
            enable_nn=True,
            rgb_width=300,
            rgb_height=300,
            fps=15.0,
            enable_depth=True,
            enable_mono=True,
            enable_imu=True,
            ir_dot_brightness=100,
            ir_flood_brightness=100
        )
        self.get_logger().info("Jetrick Camera interface successfully initialized with all topics!")

def main(args=None):
    rclpy.init(args=args)
    node = CameraTestNode()

    print("\n--- Streaming Live OAK-D Pro Camera Multi-Sensor Suite (Press Ctrl+C to Stop) ---")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            # Retrieve frames
            color = node.camera.get_latest_frame()
            left = node.camera.get_latest_left_frame()
            right = node.camera.get_latest_right_frame()
            depth = node.camera.get_latest_depth_frame()
            imu = node.camera.get_latest_imu_data()
            detections = node.camera.get_latest_detections()

            # Format status lines
            color_str = f"Color: {color.shape}" if color is not None else "Color: None"
            left_str = f"Left: {left.shape}" if left is not None else "Left: None"
            right_str = f"Right: {right.shape}" if right is not None else "Right: None"
            depth_str = f"Depth: {depth.shape}" if depth is not None else "Depth: None"
            
            # Format IMU status
            if imu is not None:
                accel = imu.linear_acceleration
                gyro = imu.angular_velocity
                quat = imu.orientation
                imu_str = f"IMU (Accel: [{accel.x:.2f}, {accel.y:.2f}, {accel.z:.2f}] | Gyro: [{gyro.x:.2f}, {gyro.y:.2f}, {gyro.z:.2f}])"
            else:
                imu_str = "IMU: None"

            print(f"{color_str} | {left_str} | {right_str} | {depth_str} | Detections: {len(detections)}")
            print(f"  {imu_str}", end="\033[A\r") # Move carriage up and carriage return to overwrite

            if detections:
                print(f"\n--- Detected Objects ({len(detections)}) ---")
                for i, det in enumerate(detections):
                    bbox = det["bbox"]
                    results = det["results"]
                    labels = ", ".join([f"Label {r['class_id']} (conf: {r['score']:.2f})" for r in results])
                    print(f" [{i}] BBox center: ({bbox['center_x']:.1f}, {bbox['center_y']:.1f}), Size: ({bbox['size_x']:.1f}x{bbox['size_y']:.1f}) | {labels}")
                print("---------------------------------------------")

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("\n\nShutting down camera verification script...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

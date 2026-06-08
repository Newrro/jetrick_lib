#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from jetrick_py.sensors import Camera
import time

class CameraTestNode(Node):
    def __init__(self):
        super().__init__('jetrick_camera_verification_node')
        # Use default MobileNet SSD (downloads automatically on start)
        self.camera = Camera(ros_node=self, enable_nn=True, rgb_width=300, rgb_height=300, fps=15.0)
        self.get_logger().info("Jetrick Camera interface successfully initialized!")

def main(args=None):
    rclpy.init(args=args)
    node = CameraTestNode()

    print("\n--- Streaming Live OAK-D Pro Camera & Detections (Press Ctrl+C to Stop) ---")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            frame = node.camera.get_latest_frame()
            detections = node.camera.get_latest_detections()

            frame_info = f"Frame: {frame.shape}" if frame is not None else "Frame: None"
            det_info = f"Detections Count: {len(detections)}"

            print(f"{frame_info} | {det_info}", end="\r")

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
        print("\nShutting down camera verification script...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

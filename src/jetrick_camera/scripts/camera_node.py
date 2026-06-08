#!/usr/bin/env python3
import os
import sys
import threading
import urllib.request
import cv2
import depthai as dai

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge

DEFAULT_MODEL_URL = "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/mobilenet-ssd_openvino_2021.4_6shave.blob"
DEFAULT_MODEL_NAME = "mobilenet-ssd.blob"

class JetrickCameraNode(Node):
    def __init__(self):
        super().__init__('jetrick_camera_node')

        # Declare parameters
        self.declare_parameter('enable_nn', True)
        self.declare_parameter('nn_path', '')
        self.declare_parameter('rgb_width', 300)
        self.declare_parameter('rgb_height', 300)
        self.declare_parameter('fps', 30.0)

        # Get parameters
        self.enable_nn = self.get_parameter('enable_nn').value
        self.nn_path = self.get_parameter('nn_path').value
        self.rgb_width = self.get_parameter('rgb_width').value
        self.rgb_height = self.get_parameter('rgb_height').value
        self.fps = self.get_parameter('fps').value

        # Initialize CV Bridge
        self.bridge = CvBridge()

        # Handle neural network model path
        if self.enable_nn:
            if not self.nn_path:
                # Resolve package models directory
                pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
                models_dir = os.path.join(pkg_dir, "models")
                os.makedirs(models_dir, exist_ok=True)
                self.nn_path = os.path.join(models_dir, DEFAULT_MODEL_NAME)

                # Download model if not present
                if not os.path.exists(self.nn_path):
                    self.get_logger().info(f"Default model not found. Downloading MobileNet SSD model from {DEFAULT_MODEL_URL}...")
                    try:
                        urllib.request.urlretrieve(DEFAULT_MODEL_URL, self.nn_path)
                        self.get_logger().info(f"Model downloaded successfully to {self.nn_path}")
                    except Exception as e:
                        self.get_logger().error(f"Failed to download default model: {e}")
                        raise e

            self.get_logger().info(f"Using neural network model: {self.nn_path}")

        # Setup DepthAI pipeline
        self.pipeline = dai.Pipeline()

        # Color Camera Node
        self.camRgb = self.pipeline.create(dai.node.ColorCamera)
        self.camRgb.setPreviewSize(self.rgb_width, self.rgb_height)
        self.camRgb.setInterleaved(False)
        self.camRgb.setFps(self.fps)
        self.camRgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)

        # XLinkOut for RGB frame
        self.xoutRgb = self.pipeline.create(dai.node.XLinkOut)
        self.xoutRgb.setStreamName("rgb")
        self.camRgb.preview.link(self.xoutRgb.input)

        if self.enable_nn:
            # Detection Network Node
            self.detectionNetwork = self.pipeline.create(dai.node.MobileNetDetectionNetwork)
            self.detectionNetwork.setConfidenceThreshold(0.5)
            self.detectionNetwork.setBlobPath(self.nn_path)
            self.camRgb.preview.link(self.detectionNetwork.input)

            # XLinkOut for Detections
            self.xoutNN = self.pipeline.create(dai.node.XLinkOut)
            self.xoutNN.setStreamName("detections")
            self.detectionNetwork.out.link(self.xoutNN.input)

        # Initialize ROS 2 publishers
        self.pub_img = self.create_publisher(Image, 'color/image_raw', 10)
        if self.enable_nn:
            self.pub_detections = self.create_publisher(Detection2DArray, 'detections', 10)

        # Connect to OAK device and start pipeline
        self.get_logger().info("Connecting to OAK-D device...")
        self.device = dai.Device(self.pipeline)
        self.get_logger().info("Connected! Starting publisher loops.")

        # Queues
        self.rgbQueue = self.device.getOutputQueue(name="rgb", maxSize=4, blocking=False)
        if self.enable_nn:
            self.detQueue = self.device.getOutputQueue(name="detections", maxSize=4, blocking=False)

        # Start thread to poll and publish
        self.running = True
        self.poll_thread = threading.Thread(target=self.poll_device)
        self.poll_thread.daemon = True
        self.poll_thread.start()

    def poll_device(self):
        while rclpy.ok() and self.running:
            try:
                inRgb = self.rgbQueue.get()
                frame = inRgb.getCvFrame()

                # Publish image message
                img_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
                img_msg.header.stamp = self.get_clock().now().to_msg()
                img_msg.header.frame_id = "camera_color_frame"
                self.pub_img.publish(img_msg)

                # Fetch and publish detections
                if self.enable_nn:
                    inDet = self.detQueue.tryGet()
                    if inDet is not None:
                        detections = inDet.detections
                        det_array_msg = Detection2DArray()
                        det_array_msg.header.stamp = img_msg.header.stamp
                        det_array_msg.header.frame_id = img_msg.header.frame_id

                        for d in detections:
                            det_msg = Detection2D()
                            # Coordinates are normalized (0..1)
                            xmin = d.xmin * self.rgb_width
                            ymin = d.ymin * self.rgb_height
                            xmax = d.xmax * self.rgb_width
                            ymax = d.ymax * self.rgb_height

                            det_msg.bbox.center.position.x = float(xmin + xmax) / 2.0
                            det_msg.bbox.center.position.y = float(ymin + ymax) / 2.0
                            det_msg.bbox.size_x = float(xmax - xmin)
                            det_msg.bbox.size_y = float(ymax - ymin)

                            hyp = ObjectHypothesisWithPose()
                            hyp.hypothesis.class_id = str(d.label)
                            hyp.hypothesis.score = float(d.confidence)
                            det_msg.results.append(hyp)

                            det_array_msg.detections.append(det_msg)

                        self.pub_detections.publish(det_array_msg)

            except Exception as e:
                self.get_logger().error(f"Error in device polling thread: {e}")

    def shutdown(self):
        self.running = False
        if hasattr(self, 'device'):
            self.device.close()

def main(args=None):
    rclpy.init(args=args)
    node = JetrickCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

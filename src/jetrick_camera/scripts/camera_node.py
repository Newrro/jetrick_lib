#!/usr/bin/env python3
import os
import sys
import time
import threading
import urllib.request
import cv2
import depthai as dai

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, Imu as ImuMsg
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult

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
        self.declare_parameter('enable_depth', True)
        self.declare_parameter('enable_mono', True)
        self.declare_parameter('enable_imu', True)
        self.declare_parameter('ir_dot_brightness', 0)
        self.declare_parameter('ir_flood_brightness', 0)

        # Get parameters
        self.enable_nn = self.get_parameter('enable_nn').value
        self.nn_path = self.get_parameter('nn_path').value
        self.rgb_width = self.get_parameter('rgb_width').value
        self.rgb_height = self.get_parameter('rgb_height').value
        self.fps = self.get_parameter('fps').value
        self.enable_depth = self.get_parameter('enable_depth').value
        self.enable_mono = self.get_parameter('enable_mono').value
        self.enable_imu = self.get_parameter('enable_imu').value
        self.ir_dot_brightness = self.get_parameter('ir_dot_brightness').value
        self.ir_flood_brightness = self.get_parameter('ir_flood_brightness').value

        # Initialize CV Bridge
        self.bridge = CvBridge()

        # Handle neural network model path
        if self.enable_nn:
            if not self.nn_path:
                pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
                models_dir = os.path.join(pkg_dir, "models")
                os.makedirs(models_dir, exist_ok=True)
                self.nn_path = os.path.join(models_dir, DEFAULT_MODEL_NAME)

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

        # 1. Color Camera
        self.camRgb = self.pipeline.create(dai.node.ColorCamera)
        self.camRgb.setPreviewSize(self.rgb_width, self.rgb_height)
        self.camRgb.setInterleaved(False)
        self.camRgb.setFps(self.fps)
        self.camRgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)

        self.xoutRgb = self.pipeline.create(dai.node.XLinkOut)
        self.xoutRgb.setStreamName("rgb")
        self.camRgb.preview.link(self.xoutRgb.input)

        if self.enable_nn:
            self.detectionNetwork = self.pipeline.create(dai.node.MobileNetDetectionNetwork)
            self.detectionNetwork.setConfidenceThreshold(0.5)
            self.detectionNetwork.setBlobPath(self.nn_path)
            self.camRgb.preview.link(self.detectionNetwork.input)

            self.xoutNN = self.pipeline.create(dai.node.XLinkOut)
            self.xoutNN.setStreamName("detections")
            self.detectionNetwork.out.link(self.xoutNN.input)

        # 2. Mono Cameras (Required for depth or if explicitly enabled)
        self.mono_width = 640
        self.mono_height = 400
        if self.enable_mono or self.enable_depth:
            self.monoLeft = self.pipeline.create(dai.node.MonoCamera)
            self.monoLeft.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            self.monoLeft.setBoardSocket(dai.CameraBoardSocket.LEFT)
            self.monoLeft.setFps(self.fps)

            self.monoRight = self.pipeline.create(dai.node.MonoCamera)
            self.monoRight.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            self.monoRight.setBoardSocket(dai.CameraBoardSocket.RIGHT)
            self.monoRight.setFps(self.fps)

            if self.enable_mono:
                self.xoutLeft = self.pipeline.create(dai.node.XLinkOut)
                self.xoutLeft.setStreamName("left")
                self.monoLeft.out.link(self.xoutLeft.input)

                self.xoutRight = self.pipeline.create(dai.node.XLinkOut)
                self.xoutRight.setStreamName("right")
                self.monoRight.out.link(self.xoutRight.input)

        # 3. Stereo Depth
        if self.enable_depth:
            self.stereo = self.pipeline.create(dai.node.StereoDepth)
            self.stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
            self.stereo.setRectifyEdgeFillColor(0) # Black margins
            self.monoLeft.out.link(self.stereo.left)
            self.monoRight.out.link(self.stereo.right)

            self.xoutDepth = self.pipeline.create(dai.node.XLinkOut)
            self.xoutDepth.setStreamName("depth")
            self.stereo.depth.link(self.xoutDepth.input)

        # 4. IMU
        if self.enable_imu:
            self.imu = self.pipeline.create(dai.node.IMU)
            self.imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER_RAW, 100)
            self.imu.enableIMUSensor(dai.IMUSensor.GYROSCOPE_RAW, 100)
            self.imu.enableIMUSensor(dai.IMUSensor.ROTATION_VECTOR, 100)
            self.imu.setBatchReportThreshold(1)
            self.imu.setMaxBatchReports(10)

            self.xoutImu = self.pipeline.create(dai.node.XLinkOut)
            self.xoutImu.setStreamName("imu")
            self.imu.out.link(self.xoutImu.input)

        # Initialize ROS 2 publishers
        self.pub_img = self.create_publisher(Image, 'color/image_raw', 10)
        self.pub_info = self.create_publisher(CameraInfo, 'color/camera_info', 10)

        if self.enable_nn:
            self.pub_detections = self.create_publisher(Detection2DArray, 'detections', 10)

        if self.enable_mono:
            self.pub_left = self.create_publisher(Image, 'left/image_raw', 10)
            self.pub_left_info = self.create_publisher(CameraInfo, 'left/camera_info', 10)
            self.pub_right = self.create_publisher(Image, 'right/image_raw', 10)
            self.pub_right_info = self.create_publisher(CameraInfo, 'right/camera_info', 10)

        if self.enable_depth:
            self.pub_depth = self.create_publisher(Image, 'depth/image_raw', 10)
            self.pub_depth_info = self.create_publisher(CameraInfo, 'depth/camera_info', 10)

        if self.enable_imu:
            self.pub_imu = self.create_publisher(ImuMsg, 'imu/data_raw', 10)

        # Connect to OAK device and start pipeline
        self.get_logger().info("Connecting to OAK-D device...")
        self.device = dai.Device(self.pipeline)
        self.get_logger().info("Connected! Fetching calibration matrices.")

        # Cache calibration infos
        self.camera_info_msg = self.get_camera_info(dai.CameraBoardSocket.CAM_A, self.rgb_width, self.rgb_height)
        if self.enable_mono or self.enable_depth:
            self.left_info_msg = self.get_camera_info(dai.CameraBoardSocket.LEFT, self.mono_width, self.mono_height)
            self.right_info_msg = self.get_camera_info(dai.CameraBoardSocket.RIGHT, self.mono_width, self.mono_height)
            if self.enable_depth:
                self.depth_info_msg = self.right_info_msg # Depth matches the right mono camera reference frame

        # Apply initial IR settings
        self.update_ir_brightness()

        # Dynamic parameter callback
        self.add_on_set_parameters_callback(self.parameter_callback)

        # Queues
        self.rgbQueue = self.device.getOutputQueue(name="rgb", maxSize=4, blocking=False)
        if self.enable_nn:
            self.detQueue = self.device.getOutputQueue(name="detections", maxSize=4, blocking=False)
        if self.enable_mono:
            self.leftQueue = self.device.getOutputQueue(name="left", maxSize=4, blocking=False)
            self.rightQueue = self.device.getOutputQueue(name="right", maxSize=4, blocking=False)
        if self.enable_depth:
            self.depthQueue = self.device.getOutputQueue(name="depth", maxSize=4, blocking=False)
        if self.enable_imu:
            self.imuQueue = self.device.getOutputQueue(name="imu", maxSize=20, blocking=False)

        # Start thread to poll and publish
        self.running = True
        self.poll_thread = threading.Thread(target=self.poll_device)
        self.poll_thread.daemon = True
        self.poll_thread.start()

    def update_ir_brightness(self):
        try:
            self.device.setIrLaserDotProjectorBrightness(self.ir_dot_brightness)
            self.device.setIrFloodLightBrightness(self.ir_flood_brightness)
            self.get_logger().info(f"Set IR brightness: Dot={self.ir_dot_brightness}mA, Flood={self.ir_flood_brightness}mA")
        except Exception as e:
            self.get_logger().error(f"Failed to set IR project settings: {e}")

    def parameter_callback(self, params):
        success = True
        reason = ""
        for param in params:
            if param.name == 'ir_dot_brightness':
                self.ir_dot_brightness = param.value
                self.update_ir_brightness()
            elif param.name == 'ir_flood_brightness':
                self.ir_flood_brightness = param.value
                self.update_ir_brightness()
        return SetParametersResult(successful=success, reason=reason)

    def get_camera_info(self, socket, width, height):
        try:
            calibData = self.device.readCalibration()
            intrinsics = calibData.getCameraIntrinsics(socket, width, height)
            dist_coeffs = calibData.getDistortionCoefficients(socket)

            d = list(dist_coeffs)[:5]
            while len(d) < 5:
                d.append(0.0)

            cam_info = CameraInfo()
            cam_info.width = width
            cam_info.height = height
            cam_info.distortion_model = "plumb_bob"
            cam_info.d = d

            # K (3x3 intrinsic matrix)
            cam_info.k = [
                intrinsics[0][0], intrinsics[0][1], intrinsics[0][2],
                intrinsics[1][0], intrinsics[1][1], intrinsics[1][2],
                intrinsics[2][0], intrinsics[2][1], intrinsics[2][2]
            ]

            # R (3x3 rectification matrix, identity)
            cam_info.r = [
                1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, 1.0
            ]

            # P (3x4 projection matrix)
            cam_info.p = [
                intrinsics[0][0], intrinsics[0][1], intrinsics[0][2], 0.0,
                intrinsics[1][0], intrinsics[1][1], intrinsics[1][2], 0.0,
                intrinsics[2][0], intrinsics[2][1], intrinsics[2][2], 0.0
            ]
            return cam_info

        except Exception as e:
            self.get_logger().warn(f"Could not read calibration for socket {socket}, using default approximations: {e}")
            cam_info = CameraInfo()
            cam_info.width = width
            cam_info.height = height
            cam_info.distortion_model = "plumb_bob"
            cam_info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
            f = 0.5 * width
            cam_info.k = [f, 0.0, width/2.0, 0.0, f, height/2.0, 0.0, 0.0, 1.0]
            cam_info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            cam_info.p = [f, 0.0, width/2.0, 0.0, 0.0, f, height/2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
            return cam_info

    def poll_device(self):
        while rclpy.ok() and self.running:
            try:
                # 1. Publish Color Image
                inRgb = self.rgbQueue.tryGet()
                if inRgb is not None:
                    frame = inRgb.getCvFrame()
                    img_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
                    img_msg.header.stamp = self.get_clock().now().to_msg()
                    img_msg.header.frame_id = "camera_color_frame"
                    self.pub_img.publish(img_msg)

                    self.camera_info_msg.header.stamp = img_msg.header.stamp
                    self.camera_info_msg.header.frame_id = img_msg.header.frame_id
                    self.pub_info.publish(self.camera_info_msg)

                # 2. Publish Monochrome Images
                if self.enable_mono:
                    inLeft = self.leftQueue.tryGet()
                    if inLeft is not None:
                        left_frame = inLeft.getCvFrame()
                        left_msg = self.bridge.cv2_to_imgmsg(left_frame, encoding="mono8")
                        left_msg.header.stamp = self.get_clock().now().to_msg()
                        left_msg.header.frame_id = "camera_left_frame"
                        self.pub_left.publish(left_msg)

                        self.left_info_msg.header.stamp = left_msg.header.stamp
                        self.left_info_msg.header.frame_id = left_msg.header.frame_id
                        self.pub_left_info.publish(self.left_info_msg)

                    inRight = self.rightQueue.tryGet()
                    if inRight is not None:
                        right_frame = inRight.getCvFrame()
                        right_msg = self.bridge.cv2_to_imgmsg(right_frame, encoding="mono8")
                        right_msg.header.stamp = self.get_clock().now().to_msg()
                        right_msg.header.frame_id = "camera_right_frame"
                        self.pub_right.publish(right_msg)

                        self.right_info_msg.header.stamp = right_msg.header.stamp
                        self.right_info_msg.header.frame_id = right_msg.header.frame_id
                        self.pub_right_info.publish(self.right_info_msg)

                # 3. Publish Depth Map
                if self.enable_depth:
                    inDepth = self.depthQueue.tryGet()
                    if inDepth is not None:
                        depth_frame = inDepth.getFrame() # uint16
                        depth_msg = self.bridge.cv2_to_imgmsg(depth_frame, encoding="16UC1")
                        depth_msg.header.stamp = self.get_clock().now().to_msg()
                        depth_msg.header.frame_id = "camera_right_frame"
                        self.pub_depth.publish(depth_msg)

                        self.depth_info_msg.header.stamp = depth_msg.header.stamp
                        self.depth_info_msg.header.frame_id = depth_msg.header.frame_id
                        self.pub_depth_info.publish(self.depth_info_msg)

                # 4. Publish IMU Telemetry
                if self.enable_imu:
                    inImu = self.imuQueue.tryGet()
                    if inImu is not None:
                        for packet in inImu.packets:
                            imu_msg = ImuMsg()
                            imu_msg.header.stamp = self.get_clock().now().to_msg()
                            imu_msg.header.frame_id = "camera_imu_frame"

                            # Accel
                            accel = packet.acceleroMeter
                            imu_msg.linear_acceleration.x = float(accel.x)
                            imu_msg.linear_acceleration.y = float(accel.y)
                            imu_msg.linear_acceleration.z = float(accel.z)

                            # Gyro
                            gyro = packet.gyroscope
                            imu_msg.angular_velocity.x = float(gyro.x)
                            imu_msg.angular_velocity.y = float(gyro.y)
                            imu_msg.angular_velocity.z = float(gyro.z)

                            # Orientation Quaternion
                            rv = packet.rotationVector
                            imu_msg.orientation.x = float(rv.i)
                            imu_msg.orientation.y = float(rv.j)
                            imu_msg.orientation.z = float(rv.k)
                            imu_msg.orientation.w = float(rv.real)

                            self.pub_imu.publish(imu_msg)

                # 5. Publish Detections
                if self.enable_nn:
                    inDet = self.detQueue.tryGet()
                    if inDet is not None:
                        detections = inDet.detections
                        det_array_msg = Detection2DArray()
                        det_array_msg.header.stamp = self.get_clock().now().to_msg()
                        det_array_msg.header.frame_id = "camera_color_frame"

                        for d in detections:
                            det_msg = Detection2D()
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

                # Avoid hogging CPU inside tight non-blocking polling loops
                time.sleep(0.001)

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

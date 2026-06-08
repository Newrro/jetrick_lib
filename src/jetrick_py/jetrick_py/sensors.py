import subprocess
import atexit
from sensor_msgs.msg import Imu, Image
from vision_msgs.msg import Detection2DArray
from cv_bridge import CvBridge

class IMU:
    def __init__(self, ros_node, model="bno055", bus=7, address="0x28"):
        self.node = ros_node
        self.latest_data = None
        
        # Normalize and select package/executable based on model
        model_lower = model.lower()
        if model_lower in ["bno055", "bno005"]:
            package_name = "jetrick_imu"
            executable_name = "jetrick_imu_node"
            model_param = "bno055"
        else:
            raise ValueError(f"Unsupported IMU model: {model}")

        # Convert address to integer value (decimal) for ROS 2 parameter parsing
        if isinstance(address, str):
            addr_val = int(address, 16) if address.lower().startswith("0x") else int(address)
        else:
            addr_val = int(address)

        # 1. Start the high-performance C++ driver in the background
        self.node.get_logger().info(f"Launching {model_lower} driver on /dev/i2c-{bus} at address {address}...")
        self.driver_process = subprocess.Popen([
            "ros2", "run", package_name, executable_name,
            "--ros-args", 
            "-p", f"model:={model_param}",
            "-p", f"device:=/dev/i2c-{bus}", 
            "-p", f"address:={addr_val}"
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        
        # 2. Automatically terminate the C++ driver when the main Python script closes
        atexit.register(self.driver_process.terminate)
        
        # 3. Subscribe to the raw IMU data stream coming from the driver
        self.sub = self.node.create_subscription(
            Imu, '/data', self._callback, 10
        )

    def _callback(self, msg):
        self.latest_data = msg

    def get_accel(self):
        """Returns the latest linear acceleration as an [x, y, z] list."""
        if self.latest_data:
            acc = self.latest_data.linear_acceleration
            return [acc.x, acc.y, acc.z]
        return [0.0, 0.0, 0.0]

    def get_orientation(self):
        """Returns the latest quaternion orientation as a [w, x, y, z] list."""
        if self.latest_data:
            q = self.latest_data.orientation
            return [q.w, q.x, q.y, q.z]
        return [1.0, 0.0, 0.0, 0.0]


class Camera:
    def __init__(self, ros_node, enable_nn=True, nn_path="", rgb_width=300, rgb_height=300, fps=30.0,
                 enable_depth=True, enable_mono=True, enable_imu=True, ir_dot_brightness=0, ir_flood_brightness=0):
        self.node = ros_node
        self.latest_frame = None
        self.latest_left_frame = None
        self.latest_right_frame = None
        self.latest_depth_frame = None
        self.latest_imu_data = None
        self.latest_detections = []
        self.bridge = CvBridge()

        # Start the background Python driver node
        self.node.get_logger().info("Launching OAK-D Pro camera driver node...")
        args = [
            "ros2", "run", "jetrick_camera", "camera_node.py",
            "--ros-args",
            "-p", f"enable_nn:={enable_nn}",
            "-p", f"rgb_width:={rgb_width}",
            "-p", f"rgb_height:={rgb_height}",
            "-p", f"fps:={fps}",
            "-p", f"enable_depth:={enable_depth}",
            "-p", f"enable_mono:={enable_mono}",
            "-p", f"enable_imu:={enable_imu}",
            "-p", f"ir_dot_brightness:={ir_dot_brightness}",
            "-p", f"ir_flood_brightness:={ir_flood_brightness}"
        ]
        if nn_path:
            args.extend(["-p", f"nn_path:={nn_path}"])

        self.driver_process = subprocess.Popen(
            args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )

        # Automatically terminate when the main Python script closes
        atexit.register(self.driver_process.terminate)

        # 1. Color camera subscriptions
        self.sub_img = self.node.create_subscription(
            Image, '/color/image_raw', self._img_callback, 10
        )
        if enable_nn:
            self.sub_det = self.node.create_subscription(
                Detection2DArray, '/detections', self._det_callback, 10
            )

        # 2. Mono camera subscriptions
        if enable_mono:
            self.sub_left = self.node.create_subscription(
                Image, '/left/image_raw', self._left_callback, 10
            )
            self.sub_right = self.node.create_subscription(
                Image, '/right/image_raw', self._right_callback, 10
            )

        # 3. Depth map subscription
        if enable_depth:
            self.sub_depth = self.node.create_subscription(
                Image, '/depth/image_raw', self._depth_callback, 10
            )

        # 4. Camera IMU subscription
        if enable_imu:
            self.sub_imu = self.node.create_subscription(
                Imu, '/imu/data_raw', self._imu_callback, 10
            )

    def _img_callback(self, msg):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.node.get_logger().error(f"Failed to convert color frame: {e}")

    def _left_callback(self, msg):
        try:
            self.latest_left_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except Exception as e:
            self.node.get_logger().error(f"Failed to convert left frame: {e}")

    def _right_callback(self, msg):
        try:
            self.latest_right_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except Exception as e:
            self.node.get_logger().error(f"Failed to convert right frame: {e}")

    def _depth_callback(self, msg):
        try:
            self.latest_depth_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1")
        except Exception as e:
            self.node.get_logger().error(f"Failed to convert depth frame: {e}")

    def _imu_callback(self, msg):
        self.latest_imu_data = msg

    def _det_callback(self, msg):
        detections = []
        for det in msg.detections:
            classes = []
            for res in det.results:
                classes.append({
                    "class_id": res.hypothesis.class_id,
                    "score": res.hypothesis.score
                })
            detections.append({
                "bbox": {
                    "center_x": det.bbox.center.position.x,
                    "center_y": det.bbox.center.position.y,
                    "size_x": det.bbox.size_x,
                    "size_y": det.bbox.size_y
                },
                "results": classes
            })
        self.latest_detections = detections

    def get_latest_frame(self):
        """Returns the latest color camera frame as an OpenCV BGR numpy array."""
        return self.latest_frame

    def get_latest_left_frame(self):
        """Returns the latest left monochrome frame as an OpenCV grayscale numpy array."""
        return self.latest_left_frame

    def get_latest_right_frame(self):
        """Returns the latest right monochrome frame as an OpenCV grayscale numpy array."""
        return self.latest_right_frame

    def get_latest_depth_frame(self):
        """Returns the latest depth map as a 16-bit uint OpenCV frame (depth in mm)."""
        return self.latest_depth_frame

    def get_latest_imu_data(self):
        """Returns the latest camera IMU message object."""
        return self.latest_imu_data

    def get_latest_detections(self):
        """Returns the latest neural network detections list."""
        return self.latest_detections
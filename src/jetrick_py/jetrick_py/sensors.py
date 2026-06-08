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
    def __init__(self, ros_node, enable_nn=True, nn_path="", rgb_width=300, rgb_height=300, fps=30.0):
        self.node = ros_node
        self.latest_frame = None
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
            "-p", f"fps:={fps}"
        ]
        if nn_path:
            args.extend(["-p", f"nn_path:={nn_path}"])

        self.driver_process = subprocess.Popen(
            args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )

        # Automatically terminate when the main Python script closes
        atexit.register(self.driver_process.terminate)

        # Subscriptions
        self.sub_img = self.node.create_subscription(
            Image, '/color/image_raw', self._img_callback, 10
        )
        if enable_nn:
            self.sub_det = self.node.create_subscription(
                Detection2DArray, '/detections', self._det_callback, 10
            )

    def _img_callback(self, msg):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.node.get_logger().error(f"Failed to convert image frame: {e}")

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
        """Returns the latest camera frame as an OpenCV BGR numpy array."""
        return self.latest_frame

    def get_latest_detections(self):
        """Returns the latest neural network detections list."""
        return self.latest_detections
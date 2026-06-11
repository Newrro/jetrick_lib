import subprocess
import atexit
from sensor_msgs.msg import Imu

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

import subprocess
import atexit
from sensor_msgs.msg import LaserScan

class LIDAR:
    def __init__(self, ros_node, model="c1", port="/dev/ttyUSB0", baud_rate=None, frame_id="laser_frame"):
        self.node = ros_node
        self.latest_scan = None
        
        # Map model to default baud rates
        model_name = model.lower()
        if baud_rate is None:
            if model_name == "a1":
                baud_rate = 115200
            elif model_name == "s1":
                baud_rate = 256000
            else:  # default to c1
                baud_rate = 460800
        
        # Start the local compiled C++ driver node (jetrick_lidar package) in the background
        self.node.get_logger().info(f"Launching jetrick_lidar ({model_name}) driver on port {port} (Baud: {baud_rate})...")
        self.driver_process = subprocess.Popen([
            "ros2", "run", "jetrick_lidar", "rplidar_node",
            "--ros-args", 
            "-p", f"serial_port:={port}", 
            "-p", f"serial_baudrate:={baud_rate}",
            "-p", f"frame_id:={frame_id}",
            "-p", "angle_compensate:=true"
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        
        # Automatically terminate when the main Python script closes
        atexit.register(self.driver_process.terminate)
        
        # Subscribe to the LaserScan messages
        self.sub = self.node.create_subscription(
            LaserScan, '/scan', self._callback, 10
        )

    def _callback(self, msg):
        self.latest_scan = msg

    def get_latest_scan(self):
        """Returns the latest LaserScan message object."""
        return self.latest_scan

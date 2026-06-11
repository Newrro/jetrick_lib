# Jetrick Robotics Multi-Sensor & Actuator Driver Suite

This library provides a high-performance C++, Python, and ROS 2 driver interface for the **Arjuna M1 AMR** mobile robot. It integrates motor actuators, camera pipelines, and IMU telemetry into a unified Python API wrapper.

---

### 📂 Repository Layout

```
jetrick_lib/
├── README.md               # Unified library and architecture manual
├── TODO.md                 # Project roadmap and task tracker
├── src/                    # ROS 2 package sources
│   ├── jetrick_core/       # Core launch files and RViz visualization configurations
│   ├── jetrick_imu/        # High-performance C++ BNO055 driver (SMBus I2C)
│   ├── jetrick_camera/     # Python OAK-D Pro camera driver node (DepthAI 2.x)
│   ├── jetrick_lidar/      # C++ RPLidar C1 Serial Driver node (460800 Baud)
│   ├── jetrick_motors/     # Python dual-board I2C motor and odometry nodes
│   └── jetrick_py/         # Unified high-level Python API wrapper library
└── test/                   # Verification and interactive testing scripts
    ├── test_imu.py         # Real-time BNO055 IMU reader
    ├── test_camera.py      # OAK-D Pro camera multi-sensor previewer
    ├── test_motors.py      # Interactive latching teleoperation console
    └── test_lidar.py       # LiDAR LaserScan stream monitor
```

---

## 🛠️ Package Specifications

### 1. `jetrick_imu` (C++ Driver)
Provides high-performance I2C reading for the **BNO055 IMU** sensor.
* **Architecture**: Virtual C++ base class (`IMUDriver`) enabling dynamic subclassing for alternative IMU models, resolved at runtime using a Factory Pattern inside `jetrick_imu_node.cpp`.
* **Topics Published**:
  * `/data` (`sensor_msgs/msg/Imu`): Fused orientation quaternion, angular velocity, and linear acceleration.
  * `/raw` (`sensor_msgs/msg/Imu`): Unfiltered angular velocity and linear acceleration.
  * `/mag` (`sensor_msgs/msg/MagneticField`): Magnetometer field vector.
  * `/temp` (`sensor_msgs/msg/Temperature`): Sensor board temperature.
  * `/status` (`diagnostic_msgs/msg/DiagnosticStatus`): Calibration, self-test, and clock states.
* **Services**:
  * `/reset` (`std_srvs/srv/Trigger`): Performs a hot reset of the IMU chip registers.

### 2. `jetrick_camera` (Python Driver)
Integrates the **OAK-D Pro Camera** multi-sensor suite utilizing DepthAI pipelines.
* **Features**:
  * Dynamic IR dot projector & flood LED brightness adjustment via ROS parameters.
  * Color RGB (`/color/image_raw`) camera preview calibration intrinsics.
  * Left and Right monochrome imagery (`/left/image_raw`, `/right/image_raw`).
  * Depth map estimation (`/depth/image_raw`) in `16UC1` format (depth in mm) aligned to the right mono sensor.
  * Neural network bounding-box detections (`/detections` -> `Detection2DArray`).
  * Real-time camera onboard IMU publisher (`/imu/data_raw`).

### 3. `jetrick_motors` (Python Driver)
Manages actuator controls for two board-level I2C motor controllers, and calculates/publishes wheel odometry.
* **Nodes**:
  * `motor_node.py`: Driver converting cmd_vel to I2C PWM commands.
  * `odometry_node.py`: Integrates motor encoder ticks to calculate robot position, publishing `/odom` (`nav_msgs/msg/Odometry`) and the `odom` ➡️ `base_link` transform (`tf2_ros`).
* **Kinematics Supported**:
  * **Differential Drive**: Calculates left/right wheel outputs. Automatically inverts Motor 1 direction.
  * **Mecanum Drive**: Supports sliding sideways (strafing) using full 4-wheel kinematics formulas.
  * **Drive Selection**: Controlled by the `drive_mode` parameter (`differential`, `mecanum`, or `auto` - switches automatically when lateral velocity is commanded).

### 4. `jetrick_lidar` (C++ Driver)
Provides a locally compiled integration of the official Slamtec RPLidar C++ SDK.
* **Features**:
  * Fully configurable serial parameters (baud rate, port, frame_id, angle compensation).
  * Out-of-the-box support for multiple RPLidar models (C1: 460800 baud, A1: 115200 baud, S1: 256000 baud, etc.) by adjusting launch configuration parameters.
  * **Topics Published**:
    * `/scan` (`sensor_msgs/msg/LaserScan`): Real-time high-resolution distance beam ranges.

### 5. `jetrick_py` (Python Wrapper Suite)
Provides a clean, non-blocking Python wrapper API that handles starting the background ROS 2 node subprocesses and retrieving topic streams through standard getters.

---

## 🔌 Hardware Connections & Setup

### 1. BNO055 IMU
* **Interface**: I2C bus 7.
* **Address**: Default address is `0x28`.
* **Wiring**: VCC ➡️ 3.3V, GND ➡️ GND, SDA ➡️ Pin 3, SCL ➡️ Pin 5.

### 2. Motor Controllers
* **Interface**: I2C bus 7.
* **Addresses**: Front Board: `0x09` (FL/FR), Back Board: `0x08` (BL/BR).
* **Pin Mapping**: Motor 1 is Left, Motor 2 is Right.

### 3. RPLidar C1
* **Interface**: Serial UART via USB.
* **Default Port**: `/dev/ttyUSB0` (460800 Baud Rate).
* **Permissions**: Ensure your user is in the `dialout` group: `sudo usermod -a -G dialout $USER`.

### 4. Camera USB Permissions
Create a udev rule to allow access to the OAK-D Pro's MyriadX USB controller without root privileges:
```bash
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

---

## ⚙️ Compilation & Build Instructions

Compile the workspace using `colcon`:
```bash
cd ~/jetrick_lib
colcon build --symlink-install
source install/setup.bash
```

---

## 🎮 Execution & Interactive Verification

All test verification scripts are located in the `test/` directory.

### 1. Unified Launch File (Bring up all sensors and actuators simultaneously)
```bash
ros2 launch jetrick_core jetrick.launch.py drive_mode:=auto
```
To visualize the real-time sensor streams and robot TF frames in RViz:
```bash
rviz2 -d $(ros2 pkg prefix jetrick_core)/share/jetrick_core/config/jetrick.rviz
```

### 2. Motor Teleop Control
Launch the interactive keyboard controller:
```bash
python3 test/test_motors.py --mode auto
```
* Use `w`/`s` to move forward/back, `a`/`d` to rotate, `,`/`.` to strafe, `x` to stop, `e` for emergency stop, and `q` to quit.

### 3. BNO055 IMU Telemetry
```bash
python3 test/test_imu.py
```

### 4. OAK-D Pro Camera Streaming
```bash
python3 test/test_camera.py
```

### 5. RPLidar C1 Telemetry
```bash
python3 test/test_lidar.py
```

---

## 🐍 Python Wrapper API Usage

You can import `jetrick_py` directly into any custom robotic control script. Here is how to programmatically read sensors and command motors:

```python
import rclpy
from rclpy.node import Node
import time
import threading

# Import the wrapper interfaces
from jetrick_py.sensors import IMU, Camera, LIDAR
from jetrick_py import Motors

class CustomRobotController(Node):
    def __init__(self):
        super().__init__('custom_robot_controller')
        
        # 1. Initialize Motors & Odometry (starts background process automatically)
        self.motors = Motors(self, i2c_bus=7, drive_mode='auto')
        
        # 2. Initialize IMU (starts background C++ node automatically)
        self.imu = IMU(self, model="bno055", bus=7, address="0x28")
        
        # 3. Initialize Camera (starts background DepthAI node automatically)
        self.camera = Camera(self, enable_depth=True, enable_imu=True)
        
        # 4. Initialize LiDAR (starts background C++ driver automatically)
        self.lidar = LIDAR(self, model="rplidar_c1", port="/dev/ttyUSB0")

def main():
    rclpy.init()
    node = CustomRobotController()
    
    # Spin ROS 2 in a background thread
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    
    try:
        # Move forward at 0.15 m/s
        node.motors.set_velocity(linear_x=0.15, linear_y=0.0, angular_z=0.0)
        
        for _ in range(20):
            # Read IMU, Encoders, and LiDAR range
            accel = node.imu.get_accel()
            ticks = node.motors.get_latest_ticks()
            scan = node.lidar.get_latest_scan()
            
            mid_range = scan.ranges[len(scan.ranges)//2] if scan else float('nan')
            print(f"Accel: {accel} | Ticks: {ticks} | Center Scan: {mid_range:.3f}m")
            time.sleep(0.1)
            
    finally:
        # Stop motors and clean up
        node.motors.set_velocity(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

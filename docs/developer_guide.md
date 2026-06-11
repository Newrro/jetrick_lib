# Developer & Architecture Guide

Welcome to the **Jetrick Robotics Driver Suite** developer manual. This document outlines the architectural patterns, communication flows, component designs, and best practices for extending and maintaining this suite.

---

## 🏛️ System Architecture Overview

The Jetrick driver suite is designed to bridge the gap between high-speed robotic hardware drivers and client-facing python scripting. It employs a **decoupled runner-client model** using ROS 2 as the messaging middleware.

```mermaid
graph TD
    ClientApp[Client Python Script] <--> |Import| WrapperAPI[jetrick_py Wrapper]
    WrapperAPI --> |1. Launches Subprocesses| ROSNodes
    WrapperAPI <--> |2. Pub/Sub ROS 2 Topics| ROSNodes[ROS 2 Node Layer]
    
    subgraph ROS 2 Node Layer [ROS 2 Driver Nodes]
        IMUNode[jetrick_imu_node C++]
        MotorNode[motor_node Python]
        OdomNode[odometry_node Python]
        LidarNode[rplidar_node C++]
        CameraNode[camera_node Python]
    end

    IMUNode <--> |I2C Bus 7| BNO055[BNO055 IMU]
    MotorNode <--> |I2C Bus 7| MotorControllers[Front/Back Arduino Boards]
    LidarNode <--> |Serial USB| RPLidar[RPLidar C1]
    CameraNode <--> |USB MyriadX| OAKD[OAK-D Pro Camera]
```

### Key Architecture Benefits:
1. **Decoupled Packaging**: The driver nodes contain hardware logic and kinematics, while the client wrapper contains only interface API.
2. **Crash Isolation**: If a hardware driver node crashes, it does not crash the client application process. The wrapper can capture stderr or restart the process.
3. **No Workspace Lock-in**: Developers and users can run Python scripts anywhere on the system once the underlying packages are installed or compiled.

---

## 📦 Component Breakdown

### 1. `jetrick_motors` (Python Package)
- **Kinematics**: Implements standard differential drive and 4-wheel mecanum kinematics.
- **I2C Protocol**: Communicates via `smbus2` to two board-level I2C motor controllers:
  - Front Board (`0x09`): Front-Left (FL) and Front-Right (FR) wheels.
  - Back Board (`0x08`): Back-Left (BL) and Back-Right (BR) wheels.
- **Odometry Node**: Subscribes to wheel ticks from the motor node and publishes coordinate transforms (`odom` ➡️ `base_link`) and `/odom` messages.

### 2. `jetrick_imu` (C++ Package)
Uses a virtual factory pattern to allow runtime IMU driver substitution.
- **IMUDriver Interface**: Abstract base class (`IMUDriver`) declaring virtualization interfaces for calibration, reading, and resetting.
- **BNO055 SMBus Driver**: High-performance I2C implementation inheriting from `IMUDriver`.

### 3. `jetrick_camera` (Python Package)
Encapsulates DepthAI pipeline management. It launches DepthAI's C++ library bindings under Python, processing and publishing Depth Maps, RGB, Monochrome Left/Right, detections, and onboard IMU data.

### 4. `jetrick_lidar` (C++ Package)
Integrates Slamtec's official C++ SDK to communicate with RPLidar hardware, supporting custom scan frequencies and dynamic angle compensation.

---

## 🛠️ How to Add a New Sensor Driver

To integrate a new sensor (e.g., an ultrasonic sensor or a new IMU model):

### Step 1: Create the ROS 2 Driver Package
For a Python node, use `ament_python`:
```bash
ros2 pkg create --build-type ament_python my_new_sensor --dependencies rclpy sensor_msgs
```
Write your driver logic inside the package to publish standard ROS 2 message types (like `sensor_msgs/msg/Range`).

### Step 2: Add a Python Wrapper in `jetrick_py`
1. Create a wrapper module `src/jetrick_py/jetrick_py/sensors/my_sensor.py`:
```python
import subprocess
import atexit
from sensor_msgs.msg import Range

class MySensor:
    def __init__(self, ros_node, topic="/sensor/range"):
        self.node = ros_node
        self.latest_range = None
        
        # Start background driver node
        self.driver_process = subprocess.Popen([
            "ros2", "run", "my_new_sensor", "sensor_node"
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        
        atexit.register(self.driver_process.terminate)
        
        # Subscribe
        self.sub = self.node.create_subscription(
            Range, topic, self._callback, 10
        )
        
    def _callback(self, msg):
        self.latest_range = msg.range
        
    def get_range(self):
        return self.latest_range
```
2. Import and expose the class in `src/jetrick_py/jetrick_py/sensors/__init__.py` and `src/jetrick_py/jetrick_py/__init__.py`.

---

## 🧪 Development Workflow
- **Clean Workspace**: `rm -rf build/ install/ log/`
- **Build**: `colcon build --symlink-install`
- **Verify**: Source the workspace using `source install/setup.bash` and execute the test scripts under `test/`.

# Project Roadmap & Task Tracker

This file tracks the development progress of the `jetrick_lib` library, sensor integrations, and future steps.

---

## 🛠️ Work Accomplished

### 1. Motors & Core
- [x] Implemented motor control interface and hardware drivers.

### 2. IMU Sensor Integration
- [x] Created unified `jetrick_imu::IMUDriver` virtual base class interface.
- [x] Ported/refactored BNO055 I2C driver to inherit from unified `IMUDriver`.
- [x] Created `jetrick_imu_node` in C++ utilizing a factory pattern to dynamically select and launch drivers.

### 3. OAK-D Pro Camera Integration
- [x] Created `jetrick_camera` ROS 2 package.
- [x] Implemented `camera_node.py` using DepthAI 2.x pipeline.
- [x] Published **Color RGB** images and **CameraInfo** (intrinsics/distortion) directly read from camera EEPROM.
- [x] Published **Mono Left** and **Mono Right** camera images and calibration info.
- [x] Published **Stereo Depth** maps (`16UC1` encoding in mm) aligned to the right sensor.
- [x] Published onboard **IMU telemetry** (accel, gyro, orientation quaternion).
- [x] Implemented **Dynamic IR projector & Flood LED** controls via runtime ROS parameters.

### 4. Python API Wrapper (`jetrick_py`)
- [x] Created background process managers for IMU and Camera.
- [x] Implemented non-blocking topic subscribers and easy-to-use Python getter APIs for all sensor streams.

---

## 📋 What to Do Next

### 1. Integrate Other Sensors
- [x] Research and design base drivers for other target sensors (e.g., LiDAR, Ultrasonic, Wheel Encoders).
- [x] Implement C++ and Python abstractions matching the IMU/Camera design patterns.

### 2. Navigation & Control Loops
- [x] Implement differential drive controllers / odometry publishers.
- [x] Connect sensor feedback to motor speed control loops.

---

## ✍️ Documentation Tasks

- [x] **API Reference Manual**:
    - [x] Document all C++ virtual driver base classes (e.g., `IMUDriver`).
    - [x] Document the Python wrapper APIs in `jetrick_py` (`IMU`, `Camera`, `Motors`, `LIDAR`).
- [x] **Hardware Setup & Calibration Guides**:
    - [x] Document udev rules setup for USB devices (like MyriadX).
    - [x] Document I2C bus wiring and permissions for hardware accessories (like BNO055).
- [x] **Launch & Visualization Guides**:
    - [x] Create ROS 2 launch files to start all sensors simultaneously.
    - [x] Create standard RViz configuration files (`.rviz`) for quick sensor suite inspection.

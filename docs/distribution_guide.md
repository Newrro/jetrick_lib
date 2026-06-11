# Distribution & Deployment Guide

This guide details the strategies to package, install, and distribute the Jetrick Robotics suite to users, eliminating the requirement to always develop inside a source code workspace.

---

## 🚀 Option 1: Local System-Wide Installation (Recommended for Development)

Instead of forcing users to source `install/setup.bash` manually inside the git directory, we can install the package directly into the user's Python path and source the ROS 2 workspace automatically.

### Automated Setup Script (`install.sh`)
You can provide an installation script that automatically builds the workspace and installs the Python API wrapper globally/locally using pip.

```bash
#!/bin/bash
# install.sh
set -e

echo "=== Installing Jetrick Robotics Suite ==="

# 1. Install system dependencies
sudo apt-get update
sudo apt-get install -y python3-pip python3-colcon-common-extensions ros-humble-desktop

# 2. Build ROS 2 workspace
colcon build --symlink-install

# 3. Install Python API Wrapper via pip (Editable mode)
pip3 install -e src/jetrick_py

# 4. Add auto-sourcing to bashrc
if ! grep -q "jetrick_lib/install/setup.bash" ~/.bashrc; then
    echo "source $(pwd)/install/setup.bash" >> ~/.bashrc
    echo "Added sourcing to ~/.bashrc"
fi

echo "=== Installation Complete! Please restart your terminal. ==="
```

Once this is run, users can write Python scripts anywhere on their filesystem and import `jetrick_py` without needing to be inside the repository directory.

---

## 📦 Option 2: Debian Package Generation (Recommended for Production)

For commercial distribution, you can convert the ROS 2 and Python packages into standard Debian packages (`.deb`). This installs all binaries to `/opt/ros/humble/` and Python libraries to the system Python path, so users only need to run:
```bash
sudo dpkg -i ros-humble-jetrick-*.deb
```

### Steps to build Debian Packages:
Using **bloom**, the official ROS release management tool:

1. **Install bloom**:
   ```bash
   sudo apt-get install python3-bloom dpkg-dev
   ```
2. **Generate Debian source for each package**:
   Inside a package directory (e.g., `src/jetrick_motors`):
   ```bash
   bloom-generate rosdebian --os-name ubuntu --os-version jammy --ros-distro humble
   ```
3. **Build the Debian binary package**:
   ```bash
   fakeroot debian/rules binary
   ```
4. **Distribute the generated `.deb` files**:
   Distribute the debian files via an email, file transfer, or set up a custom APT repository (using `reprepro`).

---

## 🐍 Option 3: PyPI / Pip Wheel Distribution

If you wish to distribute the client API wrapper `jetrick_py` independently (e.g., for developers writing code on remote PCs that talk to a robot running the driver nodes):

1. **Build Python Wheel**:
   ```bash
   cd src/jetrick_py
   python3 setup.py bdist_wheel
   ```
2. **Install Wheel**:
   Users can copy the `.whl` file to their PC and install it:
   ```bash
   pip3 install dist/jetrick_py-0.0.0-py3-none-any.whl
   ```
3. **Usage**:
   This allows remote client scripts to import the sensor data getters (provided they have a ROS 2 DDS connection bridged to the robot).

# Distribution & Deployment Guide

This guide details the strategies to package, install, and distribute the Jetrick Robotics suite to users, eliminating the requirement to always develop inside a source code workspace.

---

## 🚀 Option 1: Local System-Wide Installation (Recommended for Development)

Instead of forcing users to source `install/setup.bash` manually inside the git directory, we can install the package directly into the user's Python path and source the ROS 2 workspace automatically.

### Automated Setup Script (`install.py`)
An automated Python installation script is provided in the repository root directory ([install.py](file:///home/arjuna/jetrick_lib/install.py)). It:
1. Verifies that your ROS 2 environment is sourced.
2. Installs system build and ROS 2 dependencies.
3. Compiles the ROS 2 workspace packages.
4. Installs the client-facing `jetrick_py` wrapper in editable python mode.
5. Automatically adds the workspace sourcing line to your `~/.bashrc`.

To run the installer:
```bash
./install.py
```

Once this is run, users can write Python scripts anywhere on their filesystem and import `jetrick_py` without needing to be inside the repository directory.

### Manual Step-by-Step Installation

If you prefer to configure the suite manually instead of running the automated script, perform the following steps:

#### Step 1: Install Required Build & ROS 2 Dependencies
Ensure your ROS 2 environment is sourced, and install the build tools and camera libraries:
```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-pip ros-humble-cv-bridge ros-humble-vision-msgs
```

#### Step 2: Build the ROS 2 Driver Nodes
Run colcon from the root of the `jetrick_lib` repository to compile the C++ drivers and configure python console entry points:
```bash
cd ~/jetrick_lib
colcon build --symlink-install
```

#### Step 3: Install the Python API Wrapper (`jetrick_py`)
Install the wrapper package into your local Python site-packages in editable development mode so any changes to the wrapper are immediately reflected system-wide:
```bash
pip3 install -e src/jetrick_py
```

#### Step 4: Configure Environment Variables
To ensure the system Python can locate the background ROS 2 nodes and topics, the workspace setup file must be sourced. Add it to your `.bashrc` so it loads automatically on every terminal startup:
```bash
echo "source ~/jetrick_lib/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

#### Step 5: Test Python Import From Outside Workspace
Move to your user's home directory (or any other directory outside the workspace) and verify the import:
```bash
cd ~
python3 -c "from jetrick_py import Motors; print('Setup validated successfully!')"
```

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

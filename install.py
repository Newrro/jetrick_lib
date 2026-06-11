#!/usr/bin/env python3
"""
Jetrick Robotics Suite — Automated Installation Script
Builds the ROS 2 workspace, installs jetrick_py in editable mode,
and adds sourcing to .bashrc.

Author: Newrro Technologies LLP & Antigravity
"""
import os
import sys
import subprocess
import shutil

def run_cmd(cmd, shell=True):
    print(f"\n> Running: {cmd}")
    try:
        subprocess.run(cmd, shell=shell, check=True)
    except subprocess.CalledProcessError as e:
        print(f"Error executing command: {e}", file=sys.stderr)
        sys.exit(1)

def main():
    print("==========================================")
    print("  Installing Jetrick Robotics Driver Suite")
    print("==========================================")
    
    # 1. Check for ROS 2 sourcing
    if 'ROS_DISTRO' not in os.environ:
        print("Warning: ROS 2 environment is not sourced in this terminal session.", file=sys.stderr)
        print("Please source your ROS 2 distro (e.g., 'source /opt/ros/humble/setup.bash') and run this script again.", file=sys.stderr)
        sys.exit(1)
        
    repo_root = os.path.dirname(os.path.abspath(__file__))
    os.chdir(repo_root)

    # 2. Install ROS 2 packages & build tools
    print("\n--- Installing System & ROS 2 Dependencies ---")
    run_cmd("sudo apt update && sudo apt install -y python3-colcon-common-extensions python3-pip ros-humble-cv-bridge ros-humble-vision-msgs")
    
    # 3. Clean and Build workspace
    print("\n--- Compiling ROS 2 Driver Packages ---")
    if os.path.exists("build") or os.path.exists("install"):
        print("Cleaning previous builds...")
        shutil.rmtree("build", ignore_errors=True)
        shutil.rmtree("install", ignore_errors=True)
        shutil.rmtree("log", ignore_errors=True)
        
    run_cmd("colcon build --symlink-install")

    # 4. Install Python API Wrapper
    print("\n--- Installing jetrick_py Python API Wrapper ---")
    run_cmd(f"{sys.executable} -m pip install -e src/jetrick_py")

    # 5. Add Auto-sourcing to .bashrc
    setup_path = os.path.join(repo_root, "install", "setup.bash")
    bashrc_path = os.path.expanduser("~/.bashrc")
    source_line = f"source {setup_path}"
    
    already_added = False
    if os.path.exists(bashrc_path):
        with open(bashrc_path, 'r') as f:
            content = f.read()
            if setup_path in content:
                already_added = True
                
    if not already_added:
        print(f"\n--- Adding setup.bash sourcing to {bashrc_path} ---")
        with open(bashrc_path, 'a') as f:
            f.write(f"\n# Jetrick Robotics ROS 2 workspace setup\n{source_line}\n")
        print("Successfully added to .bashrc!")
    else:
        print("\nSourcing config already present in .bashrc.")

    print("\n==========================================")
    print("  Installation completed successfully!")
    print("  Please open a new terminal session or run:")
    print("  source ~/.bashrc")
    print("==========================================")

if __name__ == '__main__':
    main()

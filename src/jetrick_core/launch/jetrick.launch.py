import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Declare launch arguments for easy configuration override
    i2c_bus_arg = DeclareLaunchArgument(
        'i2c_bus', default_value='7',
        description='I2C Bus number for motors and IMU'
    )
    imu_address_arg = DeclareLaunchArgument(
        'imu_address', default_value='40', # 0x28 in decimal
        description='BNO055 IMU I2C address (decimal)'
    )
    drive_mode_arg = DeclareLaunchArgument(
        'drive_mode', default_value='auto',
        description='Drive kinematics mode: auto, differential, or mecanum'
    )
    ir_dot_brightness_arg = DeclareLaunchArgument(
        'ir_dot_brightness', default_value='100',
        description='OAK-D Pro IR projector dot pattern brightness (mA)'
    )
    ir_flood_brightness_arg = DeclareLaunchArgument(
        'ir_flood_brightness', default_value='100',
        description='OAK-D Pro IR flood LED brightness (mA)'
    )
    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port', default_value='/dev/ttyUSB0',
        description='Serial port for RPLidar C1'
    )
    lidar_baudrate_arg = DeclareLaunchArgument(
        'lidar_baudrate', default_value='460800',
        description='Baudrate for LiDAR (e.g. 460800 for C1, 115200 for A1, 256000 for S1)'
    )

    # 1. IMU Driver Node (C++)
    imu_node = Node(
        package='jetrick_imu',
        executable='jetrick_imu_node',
        name='jetrick_imu_node',
        output='screen',
        parameters=[{
            'model': 'bno055',
            'device': ['/dev/i2c-', LaunchConfiguration('i2c_bus')],
            'address': LaunchConfiguration('imu_address'),
            'frame_id': 'imu_frame',
            'rate': 100.0
        }]
    )

    # 2. Camera Node (Python DepthAI)
    camera_node = Node(
        package='jetrick_camera',
        executable='camera_node.py',
        name='jetrick_camera_node',
        output='screen',
        parameters=[{
            'enable_nn': True,
            'rgb_width': 300,
            'rgb_height': 300,
            'fps': 15.0,
            'enable_depth': True,
            'enable_mono': True,
            'enable_imu': True,
            'ir_dot_brightness': LaunchConfiguration('ir_dot_brightness'),
            'ir_flood_brightness': LaunchConfiguration('ir_flood_brightness')
        }]
    )

    # 3. Motor Node (Python I2C Driver)
    motor_node = Node(
        package='jetrick_motors',
        executable='motor_node.py',
        name='motor_driver',
        output='screen',
        parameters=[{
            'i2c_bus': LaunchConfiguration('i2c_bus'),
            'front_addr': 9, # 0x09
            'back_addr': 8,  # 0x08
            'wheel_base': 0.4,
            'wheel_radius': 0.065,
            'max_pwm': 255,
            'min_pwm': 80,
            'drive_mode': LaunchConfiguration('drive_mode'),
            'feedback_rate': 20.0,
            'cmd_timeout': 0.5
        }]
    )

    # 4. Odometry Node (Python Feedback Integration)
    odom_node = Node(
        package='jetrick_motors',
        executable='odometry_node.py',
        name='odometry_node',
        output='screen',
        parameters=[{
            'wheel_radius': 0.065,
            'track_width': 0.4,
            'wheel_base': 0.4,
            'ticks_per_revolution': 740,
            'drive_mode': LaunchConfiguration('drive_mode'),
            'odom_frame': 'odom',
            'base_frame': 'base_link'
        }]
    )

    # 5. LiDAR Node (Local Compiled C++ Driver)
    lidar_node = Node(
        package='jetrick_lidar',
        executable='rplidar_node',
        name='rplidar_node',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': LaunchConfiguration('lidar_port'),
            'serial_baudrate': LaunchConfiguration('lidar_baudrate'),
            'frame_id': 'laser_frame',
            'angle_compensate': True
        }]
    )

    return LaunchDescription([
        i2c_bus_arg,
        imu_address_arg,
        drive_mode_arg,
        ir_dot_brightness_arg,
        ir_flood_brightness_arg,
        lidar_port_arg,
        lidar_baudrate_arg,
        imu_node,
        camera_node,
        motor_node,
        odom_node,
        lidar_node
    ])

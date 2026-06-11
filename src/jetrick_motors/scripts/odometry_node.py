#!/usr/bin/env python3
"""
Odometry Publisher Node — Arjuna M1 AMR
Calculates robot pose and velocity from wheel encoder ticks.
Supports both differential and mecanum drive configurations.

Author: Newrro Technologies LLP & Antigravity
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
import math


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')
        
        # Declare parameters
        self.declare_parameter('wheel_radius', 0.065)          # meters
        self.declare_parameter('track_width', 0.4)             # lateral wheel spacing (meters)
        self.declare_parameter('wheel_base', 0.4)              # longitudinal wheel spacing (meters)
        self.declare_parameter('ticks_per_revolution', 740)    # encoder ticks per revolution
        self.declare_parameter('drive_mode', 'auto')           # 'differential', 'mecanum', or 'auto'
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        
        # Load parameters
        self.r = self.get_parameter('wheel_radius').value
        self.track_width = self.get_parameter('track_width').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.ticks_per_rev = self.get_parameter('ticks_per_revolution').value
        self.drive_mode = self.get_parameter('drive_mode').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        
        # Calculate conversion factor (meters per encoder tick)
        self.meters_per_tick = (2.0 * math.pi * self.r) / self.ticks_per_rev
        
        # Robot State variables
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v_linear_x = 0.0
        self.v_linear_y = 0.0
        self.v_angular_z = 0.0
        
        # Encoder states
        self.ticks = {"FL": 0, "FR": 0, "BL": 0, "BR": 0}
        self.last_ticks = {"FL": None, "FR": None, "BL": None, "BR": None}
        self.last_time = self.get_clock().now()
        
        # Covariance matrices
        # 6x6 Pose covariance matrix (x, y, z, roll, pitch, yaw)
        self.pose_cov = [
            0.001, 0.0,   0.0, 0.0, 0.0, 0.0,
            0.0,   0.001, 0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,   0.0, 0.0, 0.0, 0.01
        ]
        
        # 6x6 Twist covariance matrix (vx, vy, vz, vroll, vpitch, vyaw)
        self.twist_cov = [
            0.01,  0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,   0.01, 0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,  0.0, 0.0, 0.0, 0.05
        ]
        
        # Subscribers
        self.create_subscription(Int32, '/FL_ticks', lambda msg: self._tick_callback("FL", msg), 10)
        self.create_subscription(Int32, '/FR_ticks', lambda msg: self._tick_callback("FR", msg), 10)
        self.create_subscription(Int32, '/BL_ticks', lambda msg: self._tick_callback("BL", msg), 10)
        self.create_subscription(Int32, '/BR_ticks', lambda msg: self._tick_callback("BR", msg), 10)
        
        # Publisher & TF Broadcaster
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Services
        self.create_service(Trigger, '/reset_odometry', self.reset_callback)
        self.get_logger().info(f'Odometry node started | Mode: {self.drive_mode.upper()} | {self.meters_per_tick:.6f} m/tick')
        
    def _tick_callback(self, wheel, msg):
        self.ticks[wheel] = msg.data
        if self.last_ticks[wheel] is None:
            self.last_ticks[wheel] = msg.data
        
        # Trigger update if we have received initial values for all wheels
        if all(val is not None for val in self.last_ticks.values()):
            self.update_odometry()
            
    def update_odometry(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        
        if dt < 0.005:  # Limit processing rate to max 200Hz
            return
            
        # Calculate tick deltas
        d_fl = (self.ticks["FL"] - self.last_ticks["FL"]) * self.meters_per_tick
        d_fr = (self.ticks["FR"] - self.last_ticks["FR"]) * self.meters_per_tick
        d_bl = (self.ticks["BL"] - self.last_ticks["BL"]) * self.meters_per_tick
        d_br = (self.ticks["BR"] - self.last_ticks["BR"]) * self.meters_per_tick
        
        # Determine kinematics equation to use
        is_mecanum = (self.drive_mode == 'mecanum')
        if self.drive_mode == 'auto':
            # Auto mode: if lateral difference is notable, treat as Mecanum
            # For pure forward, d_fl + d_br approx d_fr + d_bl.
            # Sideways motion: (d_fr + d_bl) - (d_fl + d_br) is non-zero.
            lateral_discrepancy = abs((d_fr + d_bl) - (d_fl + d_br))
            if lateral_discrepancy > 0.002:
                is_mecanum = True
                
        if is_mecanum:
            # Mecanum inverse kinematics
            dx = (d_fl + d_fr + d_bl + d_br) / 4.0
            dy = (-d_fl + d_fr + d_bl - d_br) / 4.0
            # Denominator: 4 * (longitudinal_spacing + lateral_spacing)
            # wheel_base is total length (front to back), track_width is total width
            # L = wheel_base / 2, W = track_width / 2. L + W = (wheel_base + track_width) / 2
            # 4 * (L + W) = 2 * (wheel_base + track_width)
            d_theta = (-d_fl + d_fr - d_bl + d_br) / (2.0 * (self.wheel_base + self.track_width))
        else:
            # Differential kinematics (uses average of left wheels and right wheels)
            d_left = (d_fl + d_bl) / 2.0
            d_right = (d_fr + d_br) / 2.0
            dx = (d_left + d_right) / 2.0
            dy = 0.0
            d_theta = (d_right - d_left) / self.track_width
            
        # Update orientation
        self.theta += d_theta
        
        # Transform delta movement from robot base coordinates to world odom coordinates
        delta_x = dx * math.cos(self.theta) - dy * math.sin(self.theta)
        delta_y = dx * math.sin(self.theta) + dy * math.cos(self.theta)
        
        self.x += delta_x
        self.y += delta_y
        
        # Calculate velocities
        self.v_linear_x = dx / dt
        self.v_linear_y = dy / dt
        self.v_angular_z = d_theta / dt
        
        # Save current tick values as last tick values
        for wheel in self.ticks:
            self.last_ticks[wheel] = self.ticks[wheel]
            
        self.last_time = current_time
        
        # Publish TF and Odometry msg
        self.publish_odometry(current_time)
        
    def publish_odometry(self, stamp):
        qz, qw = math.sin(self.theta / 2.0), math.cos(self.theta / 2.0)
        
        # 1. Publish TF Transform from odom to base_link
        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)
        
        # 2. Publish Odometry Message
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance = self.pose_cov
        
        odom.twist.twist.linear.x = self.v_linear_x
        odom.twist.twist.linear.y = self.v_linear_y
        odom.twist.twist.angular.z = self.v_angular_z
        odom.twist.covariance = self.twist_cov
        
        self.odom_pub.publish(odom)
        
    def reset_callback(self, request, response):
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v_linear_x = 0.0
        self.v_linear_y = 0.0
        self.v_angular_z = 0.0
        for wheel in self.ticks:
            self.last_ticks[wheel] = self.ticks[wheel]
        self.get_logger().info('Odometry state successfully reset to 0.')
        response.success = True
        response.message = "Odometry successfully reset."
        return response


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

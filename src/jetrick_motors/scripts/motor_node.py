#!/usr/bin/env python3
"""
MOTOR DRIVER NODE — Arjuna M1 AMR
Converts cmd_vel to I2C motor commands and publishes encoder feedback.
Supports both differential and mechanum drive.

Author: Newrro Technologies LLP & Antigravity
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, Bool, Float32
from jetrick_py.motors import MotorConfig, I2CMotorController, DifferentialDrive, MechanumDrive
import os

class MotorDriverNode(Node):
    def __init__(self):
        super().__init__('motor_driver')
        
        # Declare parameters with default values matching the config
        self.declare_parameter('i2c_bus', 7)
        self.declare_parameter('front_addr', 0x09)
        self.declare_parameter('back_addr', 0x08)
        self.declare_parameter('wheel_base', 0.4)
        self.declare_parameter('wheel_radius', 0.065)
        self.declare_parameter('max_pwm', 255)
        self.declare_parameter('min_pwm', 80)
        self.declare_parameter('max_linear', 0.5)
        self.declare_parameter('max_angular', 1.0)
        self.declare_parameter('feedback_rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('drive_mode', 'auto')
        
        # Load configuration from parameters
        self.config = MotorConfig()
        self.config.i2c_bus = self.get_parameter('i2c_bus').value
        self.config.front_addr = self.get_parameter('front_addr').value
        self.config.back_addr = self.get_parameter('back_addr').value
        self.config.wheel_base = self.get_parameter('wheel_base').value
        self.config.wheel_radius = self.get_parameter('wheel_radius').value
        self.config.max_pwm = self.get_parameter('max_pwm').value
        self.config.min_pwm = self.get_parameter('min_pwm').value
        self.config.max_linear = self.get_parameter('max_linear').value
        self.config.max_angular = self.get_parameter('max_angular').value
        self.config.feedback_rate = self.get_parameter('feedback_rate').value
        self.config.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.config.drive_mode = self.get_parameter('drive_mode').value
        
        # Initialize motor controller
        try:
            self.motor_ctrl = I2CMotorController(self.config)
            self.get_logger().info(f'I2C bus {self.config.i2c_bus} successfully opened.')
        except Exception as e:
            self.get_logger().error(f'I2C initialization failed: {e}')
            raise e
        
        # Initialize drive kinematic controllers
        self.diff_drive = DifferentialDrive(self.config)
        self.mech_drive = MechanumDrive(self.config)
        
        # Subscribers
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.create_subscription(Bool, '/reset_encoders', self.reset_callback, 10)
        self.create_subscription(Bool, '/estop', self.estop_callback, 10)
        
        # Publishers
        self.fl_pub = self.create_publisher(Int32, '/FL_ticks', 10)
        self.fr_pub = self.create_publisher(Int32, '/FR_ticks', 10)
        self.bl_pub = self.create_publisher(Int32, '/BL_ticks', 10)
        self.br_pub = self.create_publisher(Int32, '/BR_ticks', 10)
        
        self.fl_cur_pub = self.create_publisher(Float32, '/FL_current', 10)
        self.fr_cur_pub = self.create_publisher(Float32, '/FR_current', 10)
        self.bl_cur_pub = self.create_publisher(Float32, '/BL_current', 10)
        self.br_cur_pub = self.create_publisher(Float32, '/BR_current', 10)
        
        # Timers
        self.create_timer(1.0 / self.config.feedback_rate, self.read_encoders)
        self.last_cmd_time = self.get_clock().now()
        self.create_timer(0.1, self.check_timeout)
        
        self.get_logger().info('Jetrick Motor Driver Node started!')
        self.log_config()
     
    def log_config(self):
        self.get_logger().info(f'I2C Bus: {self.config.i2c_bus}')
        self.get_logger().info(f'Front Board Addr: 0x{self.config.front_addr:02X}, Back Board Addr: 0x{self.config.back_addr:02X}')
        self.get_logger().info(f'PWM limits: Min={self.config.min_pwm}, Max={self.config.max_pwm}')
        self.get_logger().info(f'Robot Wheel Base: {self.config.wheel_base}m, Wheel Radius: {self.config.wheel_radius}m')
        self.get_logger().info(f'Drive Kinematics Mode: {self.config.drive_mode}')
    
    def cmd_vel_callback(self, msg):
        self.last_cmd_time = self.get_clock().now()
        
        # Determine kinematics
        use_mecanum = False
        if self.config.drive_mode == 'mecanum':
            use_mecanum = True
        elif self.config.drive_mode == 'auto':
            if abs(msg.linear.y) > 0.01:
                use_mecanum = True
        
        if use_mecanum:
            fl_pwm, fl_dir, fr_pwm, fr_dir, bl_pwm, bl_dir, br_pwm, br_dir = \
                self.mech_drive.velocity_to_motor_commands(msg.linear.x, msg.linear.y, msg.angular.z)
        else:
            fl_pwm, fl_dir, fr_pwm, fr_dir, bl_pwm, bl_dir, br_pwm, br_dir = \
                self.diff_drive.velocity_to_motor_commands(msg.linear.x, msg.angular.z)
        
        # Send I2C commands to Front and Back boards
        # Note: Board 1 maps to front, Board 2 maps to back.
        # Motor 1 is Left, Motor 2 is Right.
        self.motor_ctrl.send_motor_command(self.config.front_addr, 1, fl_dir, fl_pwm)
        self.motor_ctrl.send_motor_command(self.config.front_addr, 2, fr_dir, fr_pwm)
        self.motor_ctrl.send_motor_command(self.config.back_addr, 1, bl_dir, bl_pwm)
        self.motor_ctrl.send_motor_command(self.config.back_addr, 2, br_dir, br_pwm)
    
    def read_encoders(self):
        # Front board (Motor 1: FL, Motor 2: FR)
        front = self.motor_ctrl.read_feedback(self.config.front_addr)
        if front is not None:
            self.fl_pub.publish(Int32(data=front[0]))
            self.fr_pub.publish(Int32(data=front[1]))
            self.fl_cur_pub.publish(Float32(data=front[2] / 1000.0))
            self.fr_cur_pub.publish(Float32(data=front[3] / 1000.0))
        
        # Back board (Motor 1: BL, Motor 2: BR)
        back = self.motor_ctrl.read_feedback(self.config.back_addr)
        if back is not None:
            self.bl_pub.publish(Int32(data=back[0]))
            self.br_pub.publish(Int32(data=back[1]))
            self.bl_cur_pub.publish(Float32(data=back[2] / 1000.0))
            self.br_cur_pub.publish(Float32(data=back[3] / 1000.0))
    
    def reset_callback(self, msg):
        if msg.data:
            self.motor_ctrl.reset_encoders(self.config.front_addr)
            self.motor_ctrl.reset_encoders(self.config.back_addr)
            self.get_logger().info('Encoders reset command sent to boards.')
    
    def estop_callback(self, msg):
        if msg.data:
            self.motor_ctrl.emergency_stop(self.config.front_addr)
            self.motor_ctrl.emergency_stop(self.config.back_addr)
            self.get_logger().warn('EMERGENCY STOP command sent to boards.')
    
    def check_timeout(self):
        dt = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if dt > self.config.cmd_timeout:
            for addr in [self.config.front_addr, self.config.back_addr]:
                for motor_id in [1, 2]:
                    self.motor_ctrl.send_motor_command(addr, motor_id, I2CMotorController.STOP, 0)
    
    def __del__(self):
        try:
            self.motor_ctrl.close()
        except:
            pass


def main(args=None):
    rclpy.init(args=args)
    try:
        node = MotorDriverNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Motor node error: {e}")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()

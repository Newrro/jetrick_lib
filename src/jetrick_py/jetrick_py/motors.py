"""
Motor Control Utilities Library and High-level Wrapper
Handles I2C communication, differential drive, mechanum drive,
and provides a high-level API wrapper for the ROS 2 motor node.

Author: Newrro Technologies LLP & Antigravity
"""
import subprocess
import atexit
import smbus2
import struct
import yaml
import os
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, Bool, Float32

class MotorConfig:
    """Load and manage motor configuration"""
    
    def __init__(self, config_path=None):
        # Defaults
        self.i2c_bus = 7
        self.front_addr = 0x09
        self.back_addr = 0x08
        self.wheel_base = 0.4
        self.wheel_radius = 0.065
        self.max_pwm = 255
        self.min_pwm = 80
        self.max_linear = 0.5
        self.max_angular = 1.0
        self.feedback_rate = 20.0
        self.cmd_timeout = 0.5
        self.drive_mode = 'auto'
        
        # Try to load from file
        if config_path and os.path.exists(config_path):
            self.load_config(config_path)
    
    def load_config(self, config_path):
        """Load configuration from YAML file"""
        try:
            with open(config_path, 'r') as f:
                config = yaml.safe_load(f)
            
            if 'i2c' in config:
                self.i2c_bus = config['i2c'].get('bus', self.i2c_bus)
                self.front_addr = config['i2c'].get('front_addr', self.front_addr)
                self.back_addr = config['i2c'].get('back_addr', self.back_addr)
            
            if 'robot' in config:
                self.wheel_base = config['robot'].get('wheel_base', self.wheel_base)
                self.wheel_radius = config['robot'].get('wheel_radius', self.wheel_radius)
                self.max_pwm = config['robot'].get('max_pwm', self.max_pwm)
                self.min_pwm = config['robot'].get('min_pwm', self.min_pwm)
            
            if 'drive' in config:
                self.max_linear = config['drive'].get('max_linear', self.max_linear)
                self.max_angular = config['drive'].get('max_angular', self.max_angular)
                self.drive_mode = config['drive'].get('drive_mode', self.drive_mode)
            
            self.feedback_rate = config.get('feedback_rate', self.feedback_rate)
            self.cmd_timeout = config.get('cmd_timeout', self.cmd_timeout)
            
            return True
        except Exception:
            return False


class I2CMotorController:
    """I2C motor controller interface"""
    
    # Direction constants
    STOP = 0
    CW = 1
    CCW = 2
    BRAKE = 3
    ESTOP = 99
    
    def __init__(self, config):
        self.config = config
        self.bus = smbus2.SMBus(config.i2c_bus)
    
    def send_motor_command(self, addr, motor_id, direction, pwm):
        """Send motor command via I2C"""
        try:
            # Arduino expects: [REG_MOTOR(0x00), motor_id, direction, pwm]
            self.bus.write_i2c_block_data(addr, 0x00, [motor_id, direction, pwm])
            return True
        except OSError:
            return False
    
    def read_feedback(self, addr):
        """Read encoder ticks and current from controller"""
        try:
            data = self.bus.read_i2c_block_data(addr, 0, 12)
            enc1 = struct.unpack('<l', bytes(data[0:4]))[0]
            enc2 = struct.unpack('<l', bytes(data[4:8]))[0]
            cur1 = struct.unpack('<h', bytes(data[8:10]))[0]
            cur2 = struct.unpack('<h', bytes(data[10:12]))[0]
            return (enc1, enc2, cur1, cur2)
        except OSError:
            return None
    
    def reset_encoders(self, addr):
        """Reset encoder counters"""
        try:
            self.bus.write_byte_data(addr, 0x01, 1)
            return True
        except OSError:
            return False
    
    def emergency_stop(self, addr):
        """Send emergency stop to all motors on controller"""
        for motor_id in [1, 2]:
            self.send_motor_command(addr, motor_id, self.ESTOP, 0)
    
    def close(self):
        """Close I2C bus"""
        try:
            self.bus.close()
        except:
            pass


class DifferentialDrive:
    """Differential drive kinematics"""
    
    def __init__(self, config):
        self.config = config
    
    def velocity_to_motor_commands(self, linear, angular):
        """
        Convert velocity to motor commands
        Returns: (fl_pwm, fl_dir, fr_pwm, fr_dir, bl_pwm, bl_dir, br_pwm, br_dir)
        
        IMPORTANT: Motor 1 direction is INVERTED from Motor 2
        - If Motor 2 (FR/BR) needs CW, Motor 1 (FL/BL) needs CCW
        """
        # Calculate wheel velocities
        left_vel = linear - (angular * self.config.wheel_base / 2.0)
        right_vel = linear + (angular * self.config.wheel_base / 2.0)
        
        # Convert to PWM and direction
        left_pwm, left_dir = self._velocity_to_pwm(left_vel)
        right_pwm, right_dir = self._velocity_to_pwm(right_vel)
        
        # CRITICAL FIX: Invert direction for motor 1 (FL and BL)
        left_dir_inverted = self._invert_direction(left_dir)
        
        # FL, FR, BL, BR
        return (
            left_pwm, left_dir_inverted,  # FL - Motor 1 (inverted)
            right_pwm, right_dir,          # FR - Motor 2 (normal)
            left_pwm, left_dir_inverted,  # BL - Motor 1 (inverted)
            right_pwm, right_dir           # BR - Motor 2 (normal)
        )
    
    def _velocity_to_pwm(self, velocity):
        """Convert velocity to PWM and direction"""
        if velocity > 0:
            direction = I2CMotorController.CW
        elif velocity < 0:
            direction = I2CMotorController.CCW
        else:
            direction = I2CMotorController.STOP
        
        pwm = int(abs(velocity) / self.config.max_linear * self.config.max_pwm)
        pwm = max(0, min(self.config.max_pwm, pwm))
        
        if pwm > 0 and pwm < self.config.min_pwm:
            pwm = self.config.min_pwm
        
        return pwm, direction
    
    def _invert_direction(self, direction):
        """Invert motor direction (CW <-> CCW)"""
        if direction == I2CMotorController.CW:
            return I2CMotorController.CCW
        elif direction == I2CMotorController.CCW:
            return I2CMotorController.CW
        else:
            return direction


class MechanumDrive:
    """Mechanum wheel kinematics"""
    
    def __init__(self, config):
        self.config = config
    
    def velocity_to_motor_commands(self, linear_x, linear_y, angular):
        """
        Convert velocities to mechanum motor commands
        linear_x: forward/backward
        linear_y: left/right strafe
        angular: rotation
        
        Returns: (fl_pwm, fl_dir, fr_pwm, fr_dir, bl_pwm, bl_dir, br_pwm, br_dir)
        """
        # Mechanum wheel equations
        fl_vel = linear_x - linear_y - angular
        fr_vel = linear_x + linear_y + angular
        bl_vel = linear_x + linear_y - angular
        br_vel = linear_x - linear_y + angular
        
        # Convert to PWM
        fl_pwm, fl_dir = self._velocity_to_pwm(fl_vel)
        fr_pwm, fr_dir = self._velocity_to_pwm(fr_vel)
        bl_pwm, bl_dir = self._velocity_to_pwm(bl_vel)
        br_pwm, br_dir = self._velocity_to_pwm(br_vel)
        
        # CRITICAL: Invert motor 1 directions (FL and BL)
        fl_dir = self._invert_direction(fl_dir)
        bl_dir = self._invert_direction(bl_dir)
        
        return (fl_pwm, fl_dir, fr_pwm, fr_dir, bl_pwm, bl_dir, br_pwm, br_dir)
    
    def _velocity_to_pwm(self, velocity):
        """Convert velocity to PWM and direction"""
        if velocity > 0:
            direction = I2CMotorController.CW
        elif velocity < 0:
            direction = I2CMotorController.CCW
        else:
            direction = I2CMotorController.STOP
        
        pwm = int(abs(velocity) / self.config.max_linear * self.config.max_pwm)
        pwm = max(0, min(self.config.max_pwm, pwm))
        
        if pwm > 0 and pwm < self.config.min_pwm:
            pwm = self.config.min_pwm
        
        return pwm, direction
    
    def _invert_direction(self, direction):
        """Invert motor direction"""
        if direction == I2CMotorController.CW:
            return I2CMotorController.CCW
        elif direction == I2CMotorController.CCW:
            return I2CMotorController.CW
        else:
            return direction


class Motors:
    """High-level Python API wrapper for controlling and reading feedback from motors"""
    
    def __init__(self, ros_node, i2c_bus=7, front_addr=0x09, back_addr=0x08,
                 wheel_base=0.4, wheel_radius=0.065, max_pwm=255, min_pwm=80,
                 max_linear=0.5, max_angular=1.0, feedback_rate=20.0, cmd_timeout=0.5,
                 drive_mode='auto'):
        self.node = ros_node
        self.latest_ticks = {"FL": 0, "FR": 0, "BL": 0, "BR": 0}
        self.latest_currents = {"FL": 0.0, "FR": 0.0, "BL": 0.0, "BR": 0.0}

        # Start the background driver node
        self.node.get_logger().info("Launching motor driver node...")
        args = [
            "ros2", "run", "jetrick_motors", "motor_node.py",
            "--ros-args",
            "-p", f"i2c_bus:={i2c_bus}",
            "-p", f"front_addr:={front_addr}",
            "-p", f"back_addr:={back_addr}",
            "-p", f"wheel_base:={wheel_base}",
            "-p", f"wheel_radius:={wheel_radius}",
            "-p", f"max_pwm:={max_pwm}",
            "-p", f"min_pwm:={min_pwm}",
            "-p", f"max_linear:={max_linear}",
            "-p", f"max_angular:={max_angular}",
            "-p", f"feedback_rate:={feedback_rate}",
            "-p", f"cmd_timeout:={cmd_timeout}",
            "-p", f"drive_mode:={drive_mode}"
        ]

        self.log_file = open('/tmp/jetrick_motor_node.log', 'w')
        self.driver_process = subprocess.Popen(
            args, stdout=self.log_file, stderr=subprocess.STDOUT
        )

        # Automatically terminate when the main Python script closes
        def cleanup():
            try:
                self.driver_process.terminate()
                self.log_file.close()
            except:
                pass
        atexit.register(cleanup)


        # Create publishers
        self.pub_cmd_vel = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_reset_encoders = self.node.create_publisher(Bool, '/reset_encoders', 10)
        self.pub_estop = self.node.create_publisher(Bool, '/estop', 10)

        # Create subscriptions for feedback (using unique lambda wrappers to pass key)
        self.sub_fl_ticks = self.node.create_subscription(Int32, '/FL_ticks', lambda msg: self._tick_callback("FL", msg), 10)
        self.sub_fr_ticks = self.node.create_subscription(Int32, '/FR_ticks', lambda msg: self._tick_callback("FR", msg), 10)
        self.sub_bl_ticks = self.node.create_subscription(Int32, '/BL_ticks', lambda msg: self._tick_callback("BL", msg), 10)
        self.sub_br_ticks = self.node.create_subscription(Int32, '/BR_ticks', lambda msg: self._tick_callback("BR", msg), 10)

        self.sub_fl_cur = self.node.create_subscription(Float32, '/FL_current', lambda msg: self._current_callback("FL", msg), 10)
        self.sub_fr_cur = self.node.create_subscription(Float32, '/FR_current', lambda msg: self._current_callback("FR", msg), 10)
        self.sub_bl_cur = self.node.create_subscription(Float32, '/BL_current', lambda msg: self._current_callback("BL", msg), 10)
        self.sub_br_cur = self.node.create_subscription(Float32, '/BR_current', lambda msg: self._current_callback("BR", msg), 10)

    def _tick_callback(self, wheel, msg):
        self.latest_ticks[wheel] = msg.data

    def _current_callback(self, wheel, msg):
        self.latest_currents[wheel] = msg.data

    def set_velocity(self, linear_x, linear_y=0.0, angular_z=0.0):
        """Sends velocity command to the motor driver node."""
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.linear.y = float(linear_y)
        msg.angular.z = float(angular_z)
        self.pub_cmd_vel.publish(msg)

    def reset_encoders(self):
        """Sends a reset command to all encoders."""
        msg = Bool()
        msg.data = True
        self.pub_reset_encoders.publish(msg)

    def emergency_stop(self):
        """Sends emergency stop signal to the motor controller."""
        msg = Bool()
        msg.data = True
        self.pub_estop.publish(msg)

    def get_latest_ticks(self):
        """Returns the latest encoder ticks for all 4 wheels."""
        return self.latest_ticks

    def get_latest_currents(self):
        """Returns the latest motor current readings in Amperes."""
        return self.latest_currents

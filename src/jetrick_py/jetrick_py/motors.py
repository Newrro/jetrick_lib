"""
Motor Control High-level Python API Wrapper
Handles starting the background motor driver node and exposes velocity and feedback topics.

Author: Newrro Technologies LLP & Antigravity
"""
import subprocess
import atexit
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, Bool, Float32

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
            "ros2", "run", "jetrick_motors", "motor_node",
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

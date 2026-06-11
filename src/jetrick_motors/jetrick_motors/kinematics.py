"""
Robot Kinematics Classes for Arjuna M1 AMR
Converts target linear/angular velocities to wheel velocities and PWM commands.
"""
from .i2c_motor_controller import I2CMotorController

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
        Convert velocities to mecanum motor commands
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

"""
Motor Config Class for Arjuna M1 AMR
Handles default configuration parameters and YAML loading.
"""
import os
import yaml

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

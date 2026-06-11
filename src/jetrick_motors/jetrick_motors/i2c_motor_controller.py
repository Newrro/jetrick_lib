"""
I2C Motor Controller Class for Arjuna M1 AMR
Handles raw I2C block communication with the motor driver boards.
"""
import smbus2
import struct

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

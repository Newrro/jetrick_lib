from .sensors.imu import IMU
from .sensors.camera import Camera
from .sensors.lidar import LIDAR
from .motors import Motors

# Re-export motor configuration and kinematics classes from jetrick_motors for backward compatibility
from jetrick_motors import MotorConfig, I2CMotorController, DifferentialDrive, MechanumDrive

__all__ = ['IMU', 'Camera', 'LIDAR', 'Motors', 'MotorConfig', 'I2CMotorController', 'DifferentialDrive', 'MechanumDrive']

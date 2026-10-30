'''
Recommended plug-in order:
1. JoyStick
2. Motor
3. Wheel
4. IMU
'''

from old_versions.utils import *

if __name__ == "__main__":
    # chmod
    chmod()

    # RealSense
    # d435i_call_bike()

    # JoyStick
    joystick_call()

    # Motor
    motor_call(dev_path='/dev/ttyUSB0')

    # IMU
    imu_call(dev_path='/dev/ttyUSB2')

    # Wheel
    wheel_call(dev_path='/dev/ttyUSB1')

    # Balance Control
    # balance_call()

    # RealSense
    # d435i_call()

    # Sim2Real
    sim2real_call()

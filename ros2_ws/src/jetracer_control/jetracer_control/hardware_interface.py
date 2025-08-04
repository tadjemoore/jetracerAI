from jetracer_common.jetracer_common.rp2040_interface import RP2040Interface
from adafruit_servokit import ServoKit

class MotorHardwareInterface:
    def __init__(self, bus, addr, servo_channel, servo_min, servo_max):
        self.rp2040 = RP2040Interface(bus_num=bus, addr=addr) #rp2040 interface
        self.servo_kit = ServoKit(channels=16)
        self.servo_channel = servo_channel
        self.servo_min = servo_min
        self.servo_max = servo_max
        self.servo_kit[self.servo_channel].set_pulse_width_range(500, 2500)

    def set_motor_and_steering(self, velocity_left, velocity_right, steering_normalized):
        self.rp2040.set_motor_throttle(velocity_left, velocity_right)
        steering_angle = self._map(steering_normalized, -1.0, 1.0, self.servo_min, self.servo_max)
        self.servo_kit.servo[self.servo_channel].angle = steering_angle

    def _map(self, x, in_min, in_max, out_min, out_max):
        return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
    
    def close(self):
        self.rp2040.close()
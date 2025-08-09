from jetracer_common.rp2040_interface import RP2040Interface
#from adafruit_servokit import ServoKit
import math

class MotorHardwareInterface:
    def __init__(self, bus, left_addr, right_addr, servo_channel, servo_min, servo_max, max_speed=1.0):
        self.left_rp2040 = RP2040Interface(bus_num=bus, addr = left_addr)
        self.right_rp2040 = RP2040Interface(bus_num=bus, addr = right_addr)

        #self.servo_kit = ServoKit(channels=16)
        self.servo_channel = servo_channel
        self.servo_min = servo_min
        self.servo_max = servo_max
        self.max_speed = max_speed
        #self.servo_kit[self.servo_channel].set_pulse_width_range(500, 2500)

    def set_motor_and_steering(self, velocity_left, velocity_right, steering_angle):
        throttle_left = max(min(velocity_left / self.max_speed, 1.0), -1.0)
        throttle_right = max(min(velocity_right / self.max_speed, 1.0), -1.0)

        self.left_rp2040.set_motor_throttle(throttle_left, 0)
        self.right_rp2040.set_motor_throttle(0, throttle_right)
        
        steering_normalized = max(min( steering_angle / (math.radians(30)), 1.0, -1.0)) #+- 30 degrees
        steering_servo = self._map(steering_normalized, -1.0, 1.0, self.servo_min, self.servo_max)
        #self.servo_kit.servo[self.servo_channel].angle = steering_servo

    def _map(self, x, in_min, in_max, out_min, out_max):
        return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
    
    def close(self):
        self.left_rp2040.close()
        self.right_rp2040.close()
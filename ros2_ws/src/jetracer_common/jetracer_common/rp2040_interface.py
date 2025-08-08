import threading
import smbus2
import struct
import time


class RP2040Interface:
    CMD_SET_PWM = 0X01
    CMD_GET_ENCODERS = 0X02
    CMD_GET_VBAT = 0X03
    CMD_GET_IMU = 0X04
    CMD_SET_STEERING = 0x05

    def __init__(self, bus_num=1, addr=0x40):
        self.bus = smbus2.SMBus(bus_num)
        self.addr = addr
        self.lock = threading.Lock()

    def set_motor_throttle(self, left_speed, right_speed):
        # sets throttle only
        # rp2040 expects int 16 range [-4096, 4096]
        max_pwm = 4096
        pwm_left = int(max(-1.0, min(1.0, left_speed)) * max_pwm)
        pwm_right = int(max(-1.0, min(1.0, right_speed)) * max_pwm)
        data = struct.pack('<hh', pwm_left, pwm_right) #wheels same speed
        with self.lock:
            self._write(self.CMD_SET_PWM, data)
    
    def set_steering_angle(self, angle):
        # sets servo angle in rads
        # assume -1 is full left and 1 if full right
        pwm_min = 1000
        pwm_max = 2000
        pulse = int((angle + 1.0) / 2.0 * (pwm_max - pwm_min) + pwm_min)
        data = struct.pack('<H', pulse)
        with self.lock:
            self._write(self.CMD_SET_STEERING, data)
            
    def read_encoders(self):
        # returns (left count, rigth count) as int32
        with self.lock:
            encoders_raw = self._read(self.CMD_GET_ENCODERS, 8)
        left, right = struct.unpack('<ii', bytes(encoders_raw))
        return left, right
    
    def read_battery(self):
        # returns battery voltage as float
        with self.lock:
            battery_raw = self._read(self.CMD_GET_VBAT, 4)
        (voltage,) = struct.unpack('<f', bytes(battery_raw))
        return voltage
    
    def read_imu(self):
        #returns IMU data: (ax, ay, az, gx, gy, gz)
        # float 32 values
        with self.lock:
            imu_raw = self._read(self.CMD_GET_IMU, 24)
        return struct.unpack('<ffffff', bytes(imu_raw))
    
    def _read(self, cmd, length):
        time.sleep(0.01)
        try:
            data = self.bus.read_i2c_block_data(self.addr, cmd, length)
            time.sleep(0.05)
            return bytes(data)
        except Exception as e:
            raise IOError(f"I2C read failed (cmd={cmd}): {e}")
        
    def _write(self, cmd, data):
        time.sleep(0.01)
        try:
            self.bus.write_i2c_block_data(self.addr, cmd, list(data))
            time.sleep(0.05)
        except Exception as e:
            raise IOError(f"I2C write failed (cmd={cmd}): {e}")
    
    def close(self):
        self.bus.close()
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

    CMD_SET_PARAMS = 0x12
    CMD_SET_COEFFICIENT = 0x13
    CMD_SET_VELOCITY = 0x11

    def __init__(self, bus_num=7, addr=0x40):
        self.bus = smbus2.SMBus(bus_num)
        self.addr = addr
        self.lock = threading.Lock()
        self._delay = 0.05
    
    def checksum(self, data_bytes: bytes) -> int:
        s = 0
        for b in data_bytes:
            s = (s+b) & 0xFF
        return s

    def set_motor_throttle(self, speed):
        # sets throttle only
        # rp2040 expects int 16 range [-4096, 4096]
        max_pwm = 4096
        pmw_value = int(max(-1.0, min(1.0, speed)) * max_pwm)
        data = struct.pack('<h', pmw_value) #wheels same speed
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

    def send_velocity(self, x, y, yaw):
        x_i = int(x * 1000)
        y_i = int(y * 1000)
        yaw_i = int(yaw * 1000)
        payload = struct.pack('>hhh', x_i, y_i, yaw_i)

        head1 = 0xAA
        head2 = 0x55
        frame_type = self.CMD_SET_VELOCITY
        size = 0xBB

        frame = struct.pack('>BBBB', head1, head2, frame_type, size) + payload
        
        with self.lock:
            self._write(0, frame)

    def send_params(self, kp, ki, kd, linear_acceleration, servo_bias):
        kp_i = int(kp) & 0xFFFF
        ki_i = int(ki) & 0xFFFF
        kd_i = int(kd) & 0xFFFF
        lin_i = int(linear_acceleration * 1000) & 0xFFFF
        servo_i = int(servo_bias) & 0xFFFF
        payload = struct.pack('>HHHHH', kp_i, ki_i, kd_i, lin_i, servo_i)
        with self.lock:
            self._write(self.CMD_SET_PARAMS, payload)

    def send_coefficients(self, a, b, c, d):
        payload = struct.pack('<ffff', float(a), float(b), float(c), float(d))
        with self.lock:
            self._write(self.CMD_SET_COEFFICIENT, payload)
            
    def read_encoders(self):
        # returns (left count, rigth count) as int32
        with self.lock:
            encoders_raw = self._read(self.CMD_GET_ENCODERS, 4)
        (count,) = struct.unpack('<i', bytes(encoders_raw))
        return count
    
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
        time.sleep(self._delay)
        try:
            data = self.bus.read_i2c_block_data(self.addr, cmd, length)
            time.sleep(self._delay)
            return bytes(data)
        except Exception as e:
            raise IOError(f"I2C read failed (cmd={cmd}): {e}")
        
    def _write(self, cmd, data: bytes):
        time.sleep(self._delay)
        try:
            self.bus.write_i2c_block_data(self.addr, cmd, list(data))
            time.sleep(self._delay)
        except Exception as e:
            raise IOError(f"I2C write failed (cmd={cmd}): {e}")
    
    def close(self):
        self.bus.close()
import smbus2
import struct
#registers are subject to change
class RP2040Interface:
    def __init__(self, bus=1, address=0x10):
        self.bus = smbus2.SMBus(bus)
        self.address = address
    
    def read_battery(self):
        #registerd at 0x20, 4 bytes float, subject to change
        try:
            data = self.bus.read_i2c_block_data(self.address, 0x20, 4)
            return struct.unpack('<f', bytes(data))[0]
        except Exception as e:
            print(f"[RP2040] Battery read failed: {e}")
            return None

    def read_encoder(self):
        #registered at 0x30, two 32-bit floats, left and right
        try:
            data = self.bus.read_i2c_block_data(self.address, 0x30, 8)
            return struct.unpack('<ff', bytes(data))
        except Exception as e:
            print(f"[RP2040] Encoder read failed: {e}")
            return None, None
    
    def read_imu(self):
        #registerd at 0x40, 6 floats 
        try:
            data = self.bus.read_i2c_block_data(self.address, 0x48, 24)
            accel = struct.unpack('<fff', bytes(data[0:12]))
            gyro = struct.unpack('<fff', bytes(data[12:24]))
            return accel, gyro
        except Exception as e:
            print(f"[RP2040] IMU read failed: {e}")
            return None, None
import struct
from smbus2 import SMBus

class EncoderHardwareInterface:
    def __init__(self, bus_num=7, addr=50):
        self.bus_num = bus_num
        self.addr = addr
        self.bus = smbus2.SMBus(bus_num)

    def read_ticks(self):
        try:
            data = self.bus.read_i2c_block_data(self.addr, 0, 8)
            left_ticks, right_ticks = struct.unpack('<hh', bytes(data[:4]))
            return left_ticks, right_ticks
        except Exception as e:
            raise IOError(f"Failed to send encoder ticks: {e}")
    
    def close(self):
        self.bus.close()
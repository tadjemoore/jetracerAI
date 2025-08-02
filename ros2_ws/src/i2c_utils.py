import smbus2
import struct

class RP2040I2C:
    def __init__(self, bus_num=1, addr=0x10):
        self.bus = smbus2.SMBus(bus_num)
        self.addr =addr

    def write_floats(self, register, values):
        data = struct.pack('<' + 'f'*len(values), *values)
        self.bus.write_i2c_block_data(self.addr, register, list(data))

    def read_floats(self, register, count):
        data = self.bus.read_i2c_block_data(self.addr, register, 4*count)
        return struct.unpack('<' + 'f'*count, bytearray(data))
    
    def read_ints(self, register, count):
        data = self.bus.read_i2c_block_data(self.addr, register, 4*count)
        return struct.unpack('<' + 'i'*count, bytearray(data))
    
    def close(self):
        self.bus.close()
from typing import Any
from jetracer_common.rp2040_interface import RP2040Interface

class EncoderHardwareInterface:
    def __init__(self, bus=0, left_addr=0x50, right_addr=55):
        self.left_rp2040 = RP2040Interface(bus_num=bus, addr=left_addr)
        self.right_rp2040 = RP2040Interface(bus_num=bus, addr=right_addr)

    def read_ticks(self):
        left_ticks = self.left_rp2040.read_encoders()
        right_ticks = self.right_rp2040.read_encoders()
        return left_ticks, right_ticks
    
    def close(self):
        self.left_rp2040.close()
        self.right_rp2040.close()
from typing import Any
from jetracer_common import rp2040_interface

class EncoderHardwareInterface:
    def __init__(self, bus, addr):
        self.rp2040 = rp2040_interface.RP2040Interface(bus_num=bus, addr=addr)

    def read_ticks(self):
        return self.rp2040.read_encoder()
    
    def close(self):
        self.rp2040.close()
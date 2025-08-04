from typing import Any
from jetracer_common.jetracer_common.rp2040_interface import RP2040Interface

class EncoderHardwareInterface:
    def __init__(self, bus, addr):
        self.rp2040 = RP2040Interface(bus_num=bus, addr=addr)

    def read_ticks(self):
        return self.rp2040.read_encoders()
    
    def close(self):
        self.rp2040.close()
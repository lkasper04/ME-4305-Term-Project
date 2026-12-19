from ulab import numpy as np
from pyb import ADC, Pin, Timer


class LineSensor:
    '''Implements a driver for Romi's line sensor array'''

    def __init__(self, pins, timer, ctrl_odd, ctrl_even, white=None, black=None):
        # pins: tuple of 13 Pin objects in channel order (left -> right)
        # timer: Timer configured at no more than 5 kHz
        self.adcs = tuple(ADC(p) for p in pins)
        self.timer = timer
        # Allocate once: 10 samples per channel
        self.buffers = tuple(np.zeros(10, dtype=np.uint16) for _ in range(13))
        self.averages = np.zeros(13, dtype=np.float)
        self._ctrl_odd = Pin(ctrl_odd, Pin.OUT_PP, value=0)
        self._ctrl_even = Pin(ctrl_even, Pin.OUT_PP, value=0)
        self._all_black = False
        self.white_array = np.array(white) if white is not None else None
        self.black_array = np.array(black) if black is not None else None

    def linesensor_on(self):
        self._ctrl_odd.high()
        self._ctrl_even.high()

    def linesensor_off(self):
        self._ctrl_odd.low()
        self._ctrl_even.low()

    def read_averages(self):
        self._all_black = False
        # Each acquisition overwrites the same buffers and averages.
        if not ADC.read_timed_multi(self.adcs, self.buffers, self.timer):
            raise RuntimeError("ADC acquisition overrun")
        for i, buffer in enumerate(self.buffers):
            self.averages[i] = np.mean(buffer)
        return self.averages

    def normalize_averages(self, white=None, black=None):
        # Use pre-allocated arrays if available to prevent heap allocation churn
        w = self.white_array if self.white_array is not None else np.array(white)
        b = self.black_array if self.black_array is not None else np.array(black)

        current_adc = self.read_averages()
        q_i = (current_adc - w) / (b - w)
        w_i = np.minimum(1, np.maximum(0, q_i))
        return w_i

    def check_all_black(self, white=None, black=None, threshold=0.15, w_i=None):
        '''Returns True if most/all channels detect black based on calibration'''
        if w_i is None:
            w_i = self.normalize_averages(white, black)
        black_channels = np.sum(w_i >= threshold)
        return black_channels >= 12

    def get_centroid(self, white=None, black=None, w_i=None):
        # Returns line position relative to center (index 7)
        if w_i is None:
            w_i = self.normalize_averages(white, black)

        numerator = 0
        denominator = 0
        for i in range(13):
            j = i + 1
            numerator += j * w_i[i]
            denominator += w_i[i]

        if denominator < 0.03:
            return None
        return 7 - numerator / denominator

    def centroid(self, white=None, black=None, w_i=None):
        """Alias used by Mastermind to read the current line centroid."""
        return self.get_centroid(white=white, black=black, w_i=w_i)


if __name__ == '__main__':
    # Quick standalone test of raw readings
    PINS = (Pin.cpu.C0, Pin.cpu.B1, Pin.cpu.C1, Pin.cpu.C5, Pin.cpu.B0,
            Pin.cpu.A6, Pin.cpu.A4, Pin.cpu.A7, Pin.cpu.C3, Pin.cpu.A0,
            Pin.cpu.C2, Pin.cpu.A1, Pin.cpu.C4)
    sensor = LineSensor(PINS, Timer(6, freq=5000), Pin.cpu.B13, Pin.cpu.B14)
    while True:
        vals = sensor.read_averages()
        print(' '.join('{:4d}'.format(int(v)) for v in vals))
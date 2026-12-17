import pyb
from pyb import Pin, ADC, Timer
from ulab import numpy as np

class lineSensor:
    def __init__(self, sensor_pins, led_even_pin , led_odd_pin, timer, samples=10):
        self.n = len(sensor_pins)

        self.adcs = tuple(ADC(p) for p in sensor_pins)

        # Allocate once when setting up the driver: 10 samples per channel.
        self.buffers = tuple(np.zeros(samples, dtype=np.uint16) for _ in range(self.n))
        self.averages = np.zeros(self.n, dtype=np.float)
        self.weights = np.zeros(self.n, dtype=np.float)

        self.led_even_pin = Pin(led_even_pin, mode=Pin.OUT_PP)
        self.led_odd_pin = Pin(led_odd_pin, mode=Pin.OUT_PP)

        self.timer = timer
        self.samples = samples
        self.led_even_pin.low()
        self.led_odd_pin.low()

        self._white = None
        self._black = None

    def read_averages(self):
        self.led_even_pin.high()
        self.led_odd_pin.high()
        # Each acquisition overwrites the same buffers and averages.
        if not ADC.read_timed_multi(self.adcs, self.buffers, self.timer):
            self.led_even_pin.low()
            self.led_odd_pin.low()
            raise RuntimeError("ADC acquisition overrun")
        self.led_even_pin.low()
        self.led_odd_pin.low()
        for i, buffer in enumerate(self.buffers):
            self.averages[i] = np.mean(buffer)
        return self.averages


    def get_calibration(self, white, black):
        #We do most of the safeguarding (length checks, value errors) in main, so this just puts the white/black buffers into this class:

        self._white = np.array(white, dtype=np.float)
        self._black = np.array(black, dtype=np.float)

    def normalize(self):
        if self._white is None or self._black is None:
            raise RuntimeError("No values for white or black. Calibrate Romi")

        value = self.read_averages()

        #THIS IS BLOCKING, FIX THIS LATER
        i = 0
        while i < self.n:
            item = ( (float(value[i]) - self._white[i]) / (self._black[i] - self._white[i]) )
            item = min(1, max(0, item))
            self.weights[i] = item
            i += 1

        return self.weights

    def centroid(self):
        weights = self.normalize() 
        y_mm = tuple(range(24, -25, -4)) # List of Y-distances
        total_weight = float(np.sum(weights))

        if total_weight <= 0:
            return None, total_weight

        numerator = float(np.sum(y_mm * weights))

        centroid = numerator / total_weight

        return centroid, total_weight







        



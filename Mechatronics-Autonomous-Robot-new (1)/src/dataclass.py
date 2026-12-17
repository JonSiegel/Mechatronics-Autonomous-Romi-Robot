from array import array

class data:
    def __init__(self, interval: int, duration: int, time: array, position: array, velocity: array):
        self._interval = interval
        self._duration = duration
        self._time = time
        self._position = position
        self._velocity = velocity
        self._total = duration//interval
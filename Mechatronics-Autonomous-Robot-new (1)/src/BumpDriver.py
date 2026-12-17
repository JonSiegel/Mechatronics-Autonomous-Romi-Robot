from pyb import Pin

class BumpSensor:

    def __init__(self, left_pin: Pin, right_pin: Pin):
        # internal pull-ups hold each line high until a switch shorts it to ground
        self._left = Pin(left_pin, mode=Pin.IN, pull=Pin.PULL_UP)
        self._right = Pin(right_pin, mode=Pin.IN, pull=Pin.PULL_UP)

    def left_pressed(self):
        return self._left.value() == 0 # 0 = switch closed = pressed

    def right_pressed(self):
        return self._right.value() == 0

    def pressed(self):
        # single "any contact" signal for TaskMission
        return self.left_pressed() or self.right_pressed()


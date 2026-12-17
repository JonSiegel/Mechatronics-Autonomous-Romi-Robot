from pyb import Pin, Timer

class motor_driver:

    def __init__(self, pwm_pin: Pin, dir_pin: Pin,
                    enable_Pin: Pin, tim: Timer, chan: int):

        # Store a copy of each input parameter as an attribute
        self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)
        self._enable_pin = Pin(enable_Pin, mode=Pin.OUT_PP)
        self._pwm_chan = tim.channel(chan,
                                        pin=pwm_pin,
                                        mode=Timer.PWM,
                                        pulse_width_percent=0)
                                        
    def enable(self):
        self._enable_pin.high()
        self._pwm_chan.pulse_width_percent(0)
        self._dir_pin.low()
        
    def disable(self):
        self._enable_pin.low()
        
    def set_effort(self, effort: float):

        if effort > 100:
            effort = 100
        elif effort < -100:
            effort = -100

        
        if effort < 0:
            self._dir_pin.high()
            effort = -effort
        else:
            self._dir_pin.low()
            
        self._pwm_chan.pulse_width_percent(effort)

# Code in the following block will run when this file is run as a script, but not when used as a module in other files.

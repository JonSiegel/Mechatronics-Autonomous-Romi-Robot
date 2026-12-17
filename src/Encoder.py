from time import ticks_us, ticks_diff   # Use to get dt value in update()
from pyb import Timer, Pin

class Encoder:
    '''A quadrature encoder decoding interface encapsulated in a Python class'''

    def __init__(self, tim: Timer, chA_pin: Pin, chB_pin: Pin):
        self._tim = tim
        self._encodeYellow = tim.channel(1, pin=chB_pin, mode=Timer.ENC_AB)
        self._encodeBlue = tim.channel(2, pin=chA_pin, mode=Timer.ENC_AB)

        self._AR = self._tim.period()   #This is the auto-reload value  
    
        self.position   = 0     # Total accumulated position of the encoder
        self.prev_count = self._tim.counter()     # Counter value from the most recent update
        self.prev_time  = ticks_us()     
        self.delta      = 0     # Change in count between last two updates | count- last count
        self.dt         = 0     # Amount of time between last two updates
    
    def update(self):
        count = self._tim.counter()   # Get the current count from the timer
        time = ticks_us()

        raw_delta = count - self.prev_count

          
        if raw_delta < -(self._AR+1)/2:
                raw_delta += self._AR +1
        elif raw_delta > (self._AR +1)/2:
            raw_delta -= self._AR +1

        self.delta = raw_delta

        self.dt = ticks_diff(time, self.prev_time)

        self.position = self.position + self.delta

        self.prev_count = count
        self.prev_time = time
            
        '''Runs one update step on the encoder's timer counter to keep
           track of the change in count and check for counter reload'''
            
    def get_position(self):
        '''Returns the most recently updated value of position as determined
           within the update() method'''
        return self.position
            
    def get_velocity(self):
        if self.dt == 0:
            return 0
        '''Returns a measure of velocity using the the most recently updated
           value of delta as determined within the update() method'''
        return self.delta/self.dt
    
    def zero(self):
        self.position = 0
        self.prev_count = self._tim.counter()
        self.prev_time = ticks_us() 
        self.delta = 0
        self.dt = 0
        '''Sets the present encoder position to zero and causes future updates
           to measure with respect to the new zero position'''
        
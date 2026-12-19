from pyb import Pin, Timer
from time import ticks_us, ticks_diff   # Use to get dt value in update()

class Encoder:
    '''A quadrature encoder decoding interface encapsulated in a Python class'''

    def __init__(self, tim, chA_pin, chB_pin):
        '''Initializes an Encoder object'''

        self._tim = tim
        self._tim.channel(1, pin = chA_pin, mode = Timer.ENC_AB)
        self._tim.channel(2, pin = chB_pin, mode = Timer.ENC_AB)
        self.position   = 0              # Total accumulated position of the encoder
        self.prev_count = 0              # Counter value from the most recent update
        self.delta      = 0              # Change in count between last two updates
        self.dt         = 0              # Amount of time between last two updates
        self.prev_time  = ticks_us()     # Zero the timer (in microseconds)
    
    def update(self):
        '''Runs one update step on the encoder's timer counter to keep
           track of the change in count and check for counter reload'''
        encoder_count = self._tim.counter()            # Read encoder and update count
        start = ticks_us()                             # Set timer start value
        self.dt = ticks_diff(start, self.prev_time)
        self.prev_time = start

        self.delta = encoder_count - self.prev_count   # Compute the difference in count
       
        if self.delta < -(65536/2):                    # Check for counter overflow (- delta)
            self.delta += 65536                        # Correct delta by adding AR to delta
        elif self.delta > (65536/2):                   # Check for counter underflow (+ delta)
            self.delta -= 65536                        # Correct delta by subtracting AR from delta
        self.prev_count = encoder_count                # Store current count as previous count for next pass
        self.position += self.delta                    # Add position delta to existing position for running position count
       
            
    def get_position(self):
        '''Returns the most recently updated value of position as determined
           within the update() method'''
        return self.position
            
    def get_velocity(self):
        '''Returns a measure of velocity using the the most recently updated
           value of delta as determined within the update() method'''
        return self.delta/self.dt
    
    def zero(self):
        '''Sets the present encoder position to zero and causes future updates
           to measure with respect to the new zero position'''
        self.position = 0
        self.prev_count = self._tim.counter()
        self.delta = 0
        self.dt = 0
        self.prev_time = ticks_us()

# Code in the following block will run when this file is run as a script, but not when used as a module in other files.
if __name__ == "__main__":
    # Both encoders use two channels of separate timers
    left_encoder = Encoder(1, Pin.cpu.A9, Pin.cpu.A8)
    right_encoder = Encoder(3, Pin.cpu.B5, Pin.cpu.B4)

    left_encoder.enable()
    right_encoder.enable()
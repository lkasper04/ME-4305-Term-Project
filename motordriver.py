from pyb import Pin, Timer

class MotorDriver:

    def __init__(self, pwm_pin: Pin, dir_pin: Pin,
                 nslp_pin: Pin, tim: Timer, chan: int):

        # Store a copy of each input parameter as an attribute
        self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)
        self._nslp_pin = Pin(nslp_pin, mode=Pin.OUT_PP)
        self._pwm_chan = tim.channel(chan,
                                     pin=pwm_pin,
                                     mode=Timer.PWM,
                                     pulse_width_percent=0)
                                              
    def enable(self):
        self._nslp_pin.high()
        
    def disable(self):
        self._nslp_pin.low()
        
    def set_effort(self, effort: float):
        if effort <0:
            effort = abs(effort) # Take the absolute value of effort to pass through fn
            self._pwm_chan.pulse_width_percent(effort)
            self._dir_pin.high() # Reverse
        else:
            self._pwm_chan.pulse_width_percent(effort)
            self._dir_pin.low() # Forward
       

# Code in the following block will run when this file is run as a script, but not when used as a module in other files.
if __name__ == "__main__":
    # Both motors can use the same timer but different channels
    pwm_tim = Timer(2, freq=20_000)
    left_motor = MotorDriver(Pin.cpu.A1, Pin.cpu.A10, Pin.cpu.C9, pwm_tim, 2)
    right_motor = MotorDriver(Pin.cpu.A0, Pin.cpu.A6, Pin.cpu.A7, pwm_tim, 1)
    
    left_motor.enable()
    right_motor.enable()
    
    left_motor.set_effort(0)
    right_motor.set_effort(0)
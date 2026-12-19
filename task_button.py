from pyb import Pin
from time import ticks_ms, ticks_diff


class BlueButtonTask:
    '''Polls the blue user button and starts the mission'''

    S0_IDLE = 0
    S1_DEBOUNCE = 1
    S2_WAIT_RELEASE = 2

    def __init__(self, mission_active, pin=Pin.cpu.C13, active_low=True, debounce_ms=40):
        self._mission_active = mission_active
        pull = Pin.PULL_UP if active_low else Pin.PULL_DOWN
        self._pin = Pin(pin, Pin.IN, pull=pull)
        self._active_low = bool(active_low)
        self._debounce_ms = int(debounce_ms)

        self.state = self.S0_IDLE
        self._press_start_ms = 0

    def _is_pressed(self):
        val = self._pin.value()
        return (val == 0) if self._active_low else (val == 1)

    def run(self):
        while True:
            if self.state == self.S0_IDLE:
                if self._is_pressed():
                    self._press_start_ms = ticks_ms()
                    self.state = self.S1_DEBOUNCE

            elif self.state == self.S1_DEBOUNCE:
                if not self._is_pressed():
                    # False bounce; return to idle
                    self.state = self.S0_IDLE
                elif ticks_diff(ticks_ms(), self._press_start_ms) >= self._debounce_ms:
                    if self._mission_active is not None:
                        self._mission_active.value = True
                    self.state = self.S2_WAIT_RELEASE

            elif self.state == self.S2_WAIT_RELEASE:
                if not self._is_pressed():
                    self.state = self.S0_IDLE

            yield
import pyb
import math
from time import ticks_ms, ticks_diff
from closedloop import ClosedLoop
from motorobserver import MotorObserver


class TaskMotor:
  """Implements motor logic to interface with Romi's motor drivers"""

  def __init__(self, duration, setpoint, K_p, K_i, motor, encoder, motor_active, data,
               line_active, imu_active, wheel_setpoint, v_measured, baseline_velocity,
               straight_line_active, motor_id, mission_active=None, v_est_out=None):
    """Initializes a TaskMotor object"""
    self._duration = duration
    self._setpoint = setpoint
    self._p_gain = K_p
    self._i_gain = K_i
    self._motor = motor
    self._encoder = encoder
    self._motor_active = motor_active
    self._data = data
    self._line_active = line_active
    self._imu_active = imu_active
    self._wheel_setpoint = wheel_setpoint
    self._v_measured = v_measured
    self._baseline_velocity = baseline_velocity
    self._straight_line_active = straight_line_active
    self._motor_id = motor_id
    self._mission_active = mission_active
    self._v_est_out = v_est_out
    self._state = 0
    self._duty_cycle = 0
    self._requested_voltage = 0
    self._sat_voltage = 0
    self._start_time = None
    self._running = False
    self._closedloop = ClosedLoop()
    self._observer = MotorObserver(0.0)
    self._last_voltage = 0.0

  def _is_continuous_mode(self):
    mission_on = bool(self._mission_active.value) if self._mission_active is not None else False
    return (
        mission_on
        or bool(self._line_active.value)
        or bool(self._imu_active.value)
    )

  def run(self):
    # Define states
    S0_COLLECT_DATA = 0
    S1_CLEANUP = 1

    while True:
      # Set the FSM up as a generator
      if self._state == S0_COLLECT_DATA:

        # Run if motor test, mission, line following, or IMU maneuver is active
        if (self._motor_active.value == True
            or self._is_continuous_mode()):

          if not self._running:
            # Define idle motor state
            self._encoder.zero()
            self._motor.enable()
            self._motor.set_effort(0)

            # Reset observer, integral state, and previous voltage for a fresh run
            self._observer = MotorObserver(0.0)
            self._closedloop.reset()
            self._last_voltage = 0.0

            # Track test duration
            self._start_time = ticks_ms()
            self._running = True

          # Sample encoder each time this task is called and motor is running
          self._encoder.update()
          ticks_position = self._encoder.get_position()
          ticks_velocity = self._encoder.get_velocity()
          x = ticks_position * (2 * math.pi / 1440)  # Store converted angular position
          v = 1_000_000 * ticks_velocity * (2 * math.pi / 1440)  # Store converted angular velocity
          self._v_measured.value = v
          t = ticks_diff(ticks_ms(), self._start_time)  # Store elapsed runtime

          # Read observer velocity estimate [rad/s] from previous step
          v_est = float(self._observer.x_hat[0, 0])  # Estimated velocity
          x_est = float(self._observer.x_hat[1, 0])  # Estimated position
          d_est = float(self._observer.x_hat[2, 0])  # Estimated disturbance
          if self._v_est_out is not None:
            self._v_est_out.value = v_est

          continuous_mode = self._is_continuous_mode()

          # Store current setpoint and gains to be used by controller
          if continuous_mode:
            current_setpoint = self._wheel_setpoint.value
          elif self._straight_line_active.value == True and len(self._baseline_velocity) > 0:
            current_setpoint = self._baseline_velocity[-1]
          elif len(self._setpoint) > 0:
            current_setpoint = self._setpoint[-1]
          else:
            current_setpoint = 0

          if len(self._p_gain) > 0:
            current_p_gain = self._p_gain[-1]
          else:
            current_p_gain = 0

          if len(self._i_gain) > 0:
            current_i_gain = self._i_gain[-1]
          else:
            current_i_gain = 0

          # Run discrete PI control with conditional anti-windup using observer velocity v_est
          self._requested_voltage = self._closedloop.update(current_setpoint, v_est, current_p_gain, current_i_gain)

          # Limit controller-requested voltage to ensure it is in range
          self._sat_voltage = min(7.2, max(-7.2, self._requested_voltage))
          voltage_command = self._sat_voltage
          self._last_voltage = voltage_command  # Store voltage command for next observer update

          if not continuous_mode:
            self._data.append((voltage_command, t, x, v, x_est, v_est, d_est, self._motor_id))  # Append data point to running list

          # Convert voltage to a duty cycle
          self._duty_cycle = 100 * self._sat_voltage / 7.2

          # Set requested motor effort
          self._motor.set_effort(self._duty_cycle)

          self._observer.update(self._last_voltage, x)

          # Get the latest duration value for standalone open/closed-loop tests only
          if not continuous_mode:
            if len(self._duration) > 0:
              current_duration = self._duration[-1]
            else:
              current_duration = 1000

            # After defined trial duration, transition to cleanup
            if ticks_diff(ticks_ms(), self._start_time) >= current_duration:
              self._state = S1_CLEANUP

        else:
          self._motor.disable()
          self._running = False

      elif self._state == S1_CLEANUP:

        self._motor.disable()
        self._running = False  # Update internal motor state to idle
        self._motor_active.value = False  # Update global motor state to inactive
        self._state = S0_COLLECT_DATA

      yield  # Yield the value of next state to run
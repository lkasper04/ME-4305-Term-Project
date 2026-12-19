import math
from time import ticks_ms, ticks_diff

# Mission states are cooperative FSM states, not separately scheduled tasks
S0_WAIT = 0
S1_FOLLOW_1 = 1
S2_LANE_CHANGE = 2
S3_LINE_2_GARAGE = 3
S4_HIT_WALL = 4
S5_REVERSE_FROM_WALL = 5
S6_FACE_EXIT = 6
S7_LINE_STOP = 7
S8_BLIND_60 = 8
S9_PIVOT_LEFT_90 = 9
S10_BLIND_375 = 10
S11_REVERSE_375 = 11
S12_PIVOT_RIGHT_90_A = 12
S13_BLIND_125 = 13
S14_PIVOT_RIGHT_90_B = 14
S15_LINE_FOLLOW_REF = 15
S16_BLIND_150 = 16
S17_LINE_FOLLOW_FINAL = 17
S18_PIVOT_RIGHT_45 = 18
S19_REVERSE_390 = 19
S20_PIVOT_LEFT_45 = 20
S21_ABORT = 21

class Mastermind:
    """Priority scheduler task coordinating mission states"""

    def __init__(self, L_w_sp, R_w_sp, sensor, imu, wheel_radius, lane_width, baseline_velocity, mission_active, L_v_est, R_v_est, bump_queue, L_motor_active, R_motor_active, left_motor, right_motor):
        
        self._L_w_sp = L_w_sp
        self._R_w_sp = R_w_sp
        self._sensor = sensor
        self._imu = imu
        self._wheel_radius = float(wheel_radius)
        self._lane_width = float(lane_width)

        self._baseline = baseline_velocity
        self._mission_active = mission_active
        self._L_v_est = L_v_est
        self._R_v_est = R_v_est
        self._bump_queue = bump_queue
        self._L_motor_active = L_motor_active
        self._R_motor_active = R_motor_active
        self._left_motor = left_motor
        self._right_motor = right_motor

        # Sensor Arrays
        self._white_cal = sensor.white_array
        self._black_cal = sensor.black_array

        # Start at state 0
        self.state = S0_WAIT

        # Initialize state variables
        self._travel_distance = 0.0
        self._lateral_distance = 0.0
        self._reference_heading = 0.0
        self._last_time = ticks_ms()
        self._state_start_time = self._last_time
        self._state_setup = True
        self._line_sensor_on = False
        self._all_white_enabled = False
        self._garage_center = False
        self._garage_pivot = False
        self._pivot_heading_reference = 0.0
        self._face_exit_reference = 0.0
        self._line_follow_reference = 0.0
        self._reference_distance_capture = 0.0
        self._turn_back = False
        self._line_departed = False
        self._lines_detected = 0
        self._lane_change_lat_dist = 0.0
        self._lane_change_current_time = 0
        self._lane_change_speed = 0.0
        self._lane_change_w0 = 0.0
        self._sigma = 1
        self._lane_change_kp = 0.0

        # Result flags set by the helper methods (replace string returns)
        self._target_reached = False
        self._line_lost = False
        self._lane_change_done = False
        self._lane_change_timeout = False


    # method for departing line in lane change
    def _lane_change_depart(self, v_measured, centroid, psi, yaw_rate, elapsed_time, current_time):

        # get lateral component of lane change distance
        self._lane_change_lat_dist += abs(v_measured) * self._wheel_radius *math.sin(abs(psi)) * elapsed_time
        if centroid is None and abs(self._lane_change_lat_dist)>=0.15*self._lane_width: #make sure line has been departed before initiating return
            self._line_departed = True

        delta = self._lane_change_kp*(self._sigma*self._lane_change_w0-yaw_rate)
        self._L_w_sp.value = self._lane_change_speed - delta
        self._R_w_sp.value = self._lane_change_speed + delta

        # return after lateral displacement exceed half lane width
        if abs(self._lane_change_lat_dist)>=0.5*self._lane_width:
            self._turn_back = True
            self._lines_detected = 0
            self._lane_change_current_time = current_time
            return

        # Timeout if lane  change takes too long
        if ticks_diff(current_time, self._lane_change_current_time) >= 10000:
            self._lane_change_timeout = True

    # method for turning back to line in lane change
    def _lane_change_turn_back(self, centroid, psi, yaw_rate, current_time):
        cleared_start = False
        if centroid is None:
            self._line_departed = True 
        if self._line_departed == True:
            cleared_start = True
        elif abs(self._lane_change_lat_dist) >= 0.5*self._lane_width:
            cleared_start = True
        if cleared_start and centroid is not None: # count lines detected after returning lane change
            self._lines_detected +=1
            if self._lines_detected >2: # confirm back on line afteer lane change
                self._lane_change_done = True
                return
        else:
            self._lines_detected = 0

        if ticks_diff(current_time, self._lane_change_current_time)>= 5000:
            self._lane_change_timeout = True
            return

        omega_sp = -1.2*psi
        if omega_sp > self._lane_change_w0:
            omega_sp = self._lane_change_w0
        elif omega_sp < -self._lane_change_w0:
            omega_sp = -self._lane_change_w0
        delta = self._lane_change_kp * (omega_sp - yaw_rate)
        self._L_w_sp.value = self._lane_change_speed - delta
        self._R_w_sp.value = self._lane_change_speed + delta

    # method for controlling line sensor
    def _set_linesensor(self, active):
        if active and not self._line_sensor_on:
            self._sensor.linesensor_on()
            self._line_sensor_on = True
        elif not active and self._line_sensor_on == True:
            self._sensor.linesensor_off()
            self._line_sensor_on = False

    # method for reading the sensor
    def _read_sensor_state(self, threshold=0.15):

        if not self._line_sensor_on:
            return None, False
        wi = self._sensor.normalize_averages(self._white_cal, self._black_cal)
        all_black = bool(self._sensor.check_all_black(self._white_cal, self._black_cal, threshold, wi))
        centroid = self._sensor.get_centroid(self._white_cal, self._black_cal, wi)
        return centroid, all_black

    # method for stopping the motors
    def _stop_motors(self):
        self._L_w_sp.value = 0.0
        self._R_w_sp.value = 0.0

    # method for disabling motors on an abort
    def _abort(self):
        self._stop_motors()
        self._mission_active.value = False
        self._L_motor_active.value = False
        self._R_motor_active.value = False
        self._left_motor.set_effort(0)
        self._left_motor.disable()
        self._right_motor.set_effort(0)
        self._right_motor.disable()

    # method for reading bump press queue
        """Drain bump_queue and return True if any switch press occurred"""
        pressed = False
        while self._bump_queue.any():
            evt = self._bump_queue.get()
            # Bit 4 identifies a release; a clear bit identifies a press
            is_release = bool((evt >> 4) & 0x01)
            if not is_release:
                pressed = True
        return pressed

    # method for clearing flags & setting new references upon entering new state
    def enter_state(self, state):
        current_time = ticks_ms()
        self.state = state
        self._travel_distance = 0.0
        self._lateral_distance = 0.0
        self._heading_reference = self._imu.heading()
        self._state_start_time = current_time
        self._last_time = current_time
        self._state_setup = True
        self._garage_center = False
        self._garage_pivot = False
        self._pivot_heading_reference = self._heading_reference
        self._turn_back = False
        self._line_departed = False
        self._lines_detected = 0
        self._lane_change_lat_dist = 0.0
        self._lane_change_current_time = current_time
        self._target_reached = False
        self._line_lost = False
        self._lane_change_done = False
        self._lane_change_timeout = False

        # individualized flag cases for each state
        if state >= S17_LINE_FOLLOW_FINAL:
            self._all_white_enabled = True

        if state in (S6_FACE_EXIT, S9_PIVOT_LEFT_90, S12_PIVOT_RIGHT_90_A, S14_PIVOT_RIGHT_90_B, 
                     S18_PIVOT_RIGHT_45, S20_PIVOT_LEFT_45):
            self._face_exit_reference = self._imu.heading()

        if state == S15_LINE_FOLLOW_REF:
            self._line_follow_reference = None
            self._reference_distance_capture = 0.0

        if state in (S0_WAIT, S21_ABORT):
            self._all_white_enabled = False
            self._stop_motors()
            self._set_linesensor(False)

        elif state in (S1_FOLLOW_1, S2_LANE_CHANGE, S3_LINE_2_GARAGE, 
                       S7_LINE_STOP, S15_LINE_FOLLOW_REF, S17_LINE_FOLLOW_FINAL):
            self._set_linesensor(True)

        elif state in (S4_HIT_WALL, S5_REVERSE_FROM_WALL, S6_FACE_EXIT,
                        S8_BLIND_60, S9_PIVOT_LEFT_90, S10_BLIND_375, S11_REVERSE_375,
                        S12_PIVOT_RIGHT_90_A, S13_BLIND_125, S14_PIVOT_RIGHT_90_B, S16_BLIND_150,
                        S18_PIVOT_RIGHT_45, S19_REVERSE_390, S20_PIVOT_LEFT_45):
            self._set_linesensor(False)

    # method for resetting mission
    def reset_mission(self):
        self._mission_active.value = False
        self.enter_state(S0_WAIT)

# method for line following
    def follow_line(self, centroid, base_speed, kp_line, traveled_dist=0.0, target_dist=None, max_sp=15.0):
        self._target_reached = False
        self._line_lost = False
        if target_dist is not None and traveled_dist >= target_dist:
            self._target_reached = True
            return

        if centroid is None:
            self._line_lost = True
            return

        delta = kp_line*centroid
        self._L_w_sp.value = min(max_sp, max(0.0, float(base_speed) - delta))
        self._R_w_sp.value = min(max_sp, max(0.0, float(base_speed) + delta))

    # method for blind movement
    def drive_blind(self, traveled_dist, target_dist, left_sp, right_sp, max_sp=15.0):
        self._target_reached = False
        if target_dist is not None and abs(traveled_dist) >= abs(target_dist):
            self._target_reached = True
            return
        self._L_w_sp.value = min(max_sp, max(-max_sp, float(left_sp)))
        self._R_w_sp.value = min(max_sp, max(-max_sp, float(right_sp)))

    # method for imu based turning
    def turn_by_imu(self, psi, target_angle_rad, wheel_speed=6.0, min_speed=1.8):
        remaining = abs(target_angle_rad)- abs(psi)
        if remaining <= math.radians(2.0):
            self._stop_motors()
            return False

        # reduces wheeel speed as target heading is approached
        slowdown = math.radians(22.0)
        if remaining < slowdown:
            scale = remaining / slowdown
            speed = max(min_speed, float(wheel_speed)*scale)
        else:
            speed = float(wheel_speed)

        if target_angle_rad > 0:
            spin = speed
        else: 
            spin = -speed
        self._L_w_sp.value = -spin
        self._R_w_sp.value = spin
        return True

    # FSM that utilizes previously defined methods
    def run(self):

        while True:

            mission_on = bool(self._mission_active.value)

            if not mission_on:
                self.reset_mission()
                yield
                continue

            # use elapsed time for distance integration
            current_time = ticks_ms()
            elapsed_time = ticks_diff(current_time, self._last_time)/1000
            if elapsed_time < 0.0:
                elapsed_time = 0.001
            self._last_time  = current_time

            # check for bumps for emergency shutoff except for wall state that uses bump sensors
            bump_pressed = self._consume_bump_presses()
            if bump_pressed and self.state not in (S0_WAIT, S4_HIT_WALL, S5_REVERSE_FROM_WALL):
                self._abort()
                self.enter_state(S21_ABORT)
                yield
                continue

            if self.state == S0_WAIT:
                if mission_on:
                    self._L_motor_active.value = True
                    self._R_motor_active.value = True
                    self.enter_state(S1_FOLLOW_1)
                else:
                    self._stop_motors()
                yield
                continue

            # Get average angular velocity from the motor observer cells
            v_avg_obsv = 0.5 * (self._L_v_est.value + self._R_v_est.value)

            # Get travel distance from average angular velocity
            self._travel_distance += v_avg_obsv * self._wheel_radius*elapsed_time

            # retrieve centroid and all black value from sensor method
            centroid, all_black = self._read_sensor_state()

            # First Line Following segment
            if self.state == S1_FOLLOW_1:
                self.follow_line(centroid, self._baseline, 1.2, self._travel_distance, 400)

                if self._target_reached:
                    self.enter_state(S2_LANE_CHANGE)

            # Lane Change Departure
            elif self.state == S2_LANE_CHANGE:
                if self._state_setup == True:
                    self._turn_back = False
                    self._line_departed = False
                    self._lines_detected = 0
                    self._lane_change_lat_dist = 0.0
                    self._lane_change_current_time = current_time
                    self._lane_change_speed = float(self._baseline)
                    self._lane_change_w0 = 3.0
                    self._sigma = -1
                    self._lane_change_kp = 0.5
                    self._state_setup = False

                psi = self._imu.wrap_angle(self._imu.heading(), self._heading_reference)
                yaw_rate = self._imu.yaw_rate()

                if not self._turn_back:
                    self._lane_change_depart(v_avg_obsv, centroid, psi, yaw_rate, elapsed_time, current_time)

                else:
                    self._lane_change_turn_back(centroid, psi, yaw_rate, current_time)

                if self._lane_change_done:
                    self.enter_state(S3_LINE_2_GARAGE)
                elif self._lane_change_timeout:
                    self.enter_state(S21_ABORT)

            # Garage Entry
            elif self.state == S3_LINE_2_GARAGE:
                if not self._garage_center and not self._garage_pivot:
                    self.follow_line(centroid, self._baseline, 1.2)
                    if self._line_lost:
                        self._garage_center = True
                        self._travel_distance = 0.0
                        self._set_linesensor(False)

                elif self._garage_center == True:
                    self.drive_blind(self._travel_distance, 140, self._baseline+1.0, self._baseline)
                    if self._target_reached:
                        self._garage_center = False
                        self._garage_pivot = True
                        self._pivot_heading_reference = self._imu.heading()

                elif self._garage_pivot == True:
                    psi_pivot = -self._imu.wrap_angle(self._imu.heading(), self._pivot_heading_reference)
                    turning = self.turn_by_imu(psi_pivot, math.radians(-88)) #negative, right turn
                    if turning == False:
                        self.enter_state(S4_HIT_WALL)

            # Wall Aproach that ends on bump
            elif self.state == S4_HIT_WALL:
                if bump_pressed == True:
                    self._stop_motors()
                    self.enter_state(S5_REVERSE_FROM_WALL)
                    yield
                    continue
                self.drive_blind(self._travel_distance, 650, self._baseline, self._baseline)
                if self._target_reached:
                    self._stop_motors()
                    self.enter_state(S5_REVERSE_FROM_WALL)

            # Back away from wall
            elif self.state == S5_REVERSE_FROM_WALL:
                self.drive_blind(self._travel_distance, -25, -self._baseline, -self._baseline)
                if self._target_reached:
                    self._stop_motors()
                    self.enter_state(S6_FACE_EXIT)

            # Pivot after wall
            elif self.state == S6_FACE_EXIT:
                psi_exit = -self._imu.wrap_angle(self._imu.heading(), self._face_exit_reference)
                turning = self.turn_by_imu(psi_exit, math.radians(80)) #positive, left turn
                if turning == False:
                    self.enter_state(S7_LINE_STOP)

            # Follow Line until stop bar reached
            elif self.state == S7_LINE_STOP:
                if all_black == True:
                    self._stop_motors()
                    self.enter_state(S8_BLIND_60)
                elif centroid is not None:
                    self.follow_line(centroid, self._baseline, 1.2)
                else:
                    self._L_w_sp.value = float(self._baseline)
                    self._R_w_sp.value = float(self._baseline)

            # Drive straight after stop bar reached to prepare for left pivot 
            elif self.state == S8_BLIND_60:
                self.drive_blind(self._travel_distance, 60.0, self._baseline, self._baseline)
                if self._target_reached:
                    self._stop_motors()
                    self.enter_state(S9_PIVOT_LEFT_90)

            # Face Cup
            elif self.state == S9_PIVOT_LEFT_90:
                psi_exit = -self._imu.wrap_angle(self._imu.heading(), self._face_exit_reference)
                turning = self.turn_by_imu(psi_exit, math.radians(82)) #positive = left turn
                if turning == False:
                    self.enter_state(S10_BLIND_375)

            # Travel to cup 
            elif self.state == S10_BLIND_375:
                self.drive_blind(self._travel_distance, 375.0, self._baseline, self._baseline)
                if self._target_reached:
                    self._stop_motors()
                    self.enter_state(S11_REVERSE_375)

            # Reverse from cup
            elif self.state == S11_REVERSE_375:
                self.drive_blind(self._travel_distance, -375.0, -self._baseline, -self._baseline)
                if self._target_reached:
                    self._stop_motors()
                    self.enter_state(S12_PIVOT_RIGHT_90_A)

            # Pivot right after cup maneuver 
            elif self.state == S12_PIVOT_RIGHT_90_A:
                psi_exit = -self._imu.wrap_angle(self._imu.heading(), self._face_exit_reference)
                turning = self.turn_by_imu(psi_exit, math.radians(-80)) #negative, right turn
                if turning == False:
                    self.enter_state(S13_BLIND_125)

            # Drive straight to second pivot
            elif self.state == S13_BLIND_125:
                self.drive_blind(self._travel_distance, 125, self._baseline, self._baseline)
                if self._target_reached:
                    self._stop_motors()
                    self.enter_state(S14_PIVOT_RIGHT_90_B)

            # Pivot right 
            elif self.state == S14_PIVOT_RIGHT_90_B:
                psi_exit = -self._imu.wrap_angle(self._imu.heading(), self._face_exit_reference)
                turning = self.turn_by_imu(psi_exit, math.radians(-80)) #negative, right turn
                if turning == False:
                    self.enter_state(S15_LINE_FOLLOW_REF)

            # Follow the loop until both the travel and heading conditions are satisfied
            elif self.state == S15_LINE_FOLLOW_REF:
                current_heading = self._imu.heading()
                if centroid is not None  and self._travel_distance >=125:
                    if self._line_follow_reference is None:
                        self._line_follow_reference = current_heading
                        self._reference_distance_capture = self._travel_distance
                    else:
                        dist_since_ref = abs(self._travel_distance - self._reference_distance_capture)
                        ref_err = abs(self._imu.wrap_angle(current_heading, self._line_follow_reference))
                        if dist_since_ref >= math.pi*375 and ref_err <= math.radians(5.0):
                            self._set_linesensor(False)
                            self.enter_state(S16_BLIND_150)
                            yield
                            continue
                    self.follow_line(centroid, self._baseline, 1.2)
                else:
                    self._L_w_sp.value = float(self._baseline)
                    self._R_w_sp.value = float(self._baseline)

            # Cross the gap after the loop
            elif self.state == S16_BLIND_150:
                self.drive_blind(self._travel_distance, 150.0, self._baseline, self._baseline)
                if self._target_reached:
                    self.enter_state(S17_LINE_FOLLOW_FINAL)

            # Final line loss initiates the last pivot and reverse sequence
            elif self.state == S17_LINE_FOLLOW_FINAL:
                if centroid is not None:
                    self.follow_line(centroid, self._baseline, 1.2)
                elif self._all_white_enabled:
                    self._stop_motors()
                    self.enter_state(S18_PIVOT_RIGHT_45)
                else:
                    self._L_w_sp.value = float(self._baseline)
                    self._R_w_sp.value = float(self._baseline)       

            # Pivot so rear faces end position            
            if self.state == S18_PIVOT_RIGHT_45:
                psi_exit = -self._imu.wrap_angle(self._imu.heading(), self._face_exit_reference)
                turning = self.turn_by_imu(psi_exit, math.radians(-45)) #negative, right turn
                if turning == False:
                    self.enter_state(S19_REVERSE_390)

            elif self.state == S19_REVERSE_390:
                self.drive_blind(self._travel_distance, -390.0, -self._baseline, -self._baseline)
                if self._target_reached:
                    self._stop_motors()
                    self.enter_state(S20_PIVOT_LEFT_45)

            # Pivot for final position
            if self.state == S20_PIVOT_LEFT_45:
                psi_exit = -self._imu.wrap_angle(self._imu.heading(), self._face_exit_reference)
                turning = self.turn_by_imu(psi_exit, math.radians(45)) #positive, left turn
                if turning == False:
                    self._mission_active.value = False
                    self._stop_motors()
                    self.enter_state(S0_WAIT)

            # Abort state
            if self.state == S21_ABORT:
                self._abort()
                if not mission_on:
                    self.enter_state(S0_WAIT)
                yield
                continue

            yield
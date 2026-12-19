---
layout: default
---

# Romi Autonomous Navigation | ME 4305

An autonomous navigation project for ME 4305 using a differential-drive Romi robot, MicroPython, a 13-channel line sensor, wheel encoders, an inertial measurement unit (IMU), and bump switches. A cooperative task scheduler coordinates the robot's mission logic and independent wheel controllers.

**[Project repository](https://github.com/lkasper04/ME-4305-Term-Project)**  
**Team:** Lucas Kasper and Noah Malak  
**Official run:** [Watch the video](#official-run)

<p align="center">
  <img src="assets/romi_assembled.webp" alt="Fully assembled Romi robot with onboard electronics, wiring, and bump switches" width="400"><br>
  <em>Fully assembled Romi platform.</em>
</p>

## Project Objective

The goal was to program Romi to navigate the course autonomously using line markings and onboard sensors. The mission combines line following, a lane change, wall contact, heading-controlled turns, distance-based travel, and a final maneuver. A finite-state machine selects the next action based on sensor readings and estimated travel rather than relying on a single continuous control mode.

## Mission Strategy

| Course segment | Programmed behavior and transition |
| --- | --- |
| Start and first line | A debounced press of the blue user button starts the mission. Romi follows the first line until its estimated travel reaches 400 mm. |
| Lane change | The robot steers away from the starting line using IMU yaw-rate feedback and an estimated lateral displacement. After reaching half the configured 200 mm lane width, it turns back and confirms the next line on three consecutive mission updates. Timeouts lead to an abort. |
| Garage and wall | Romi follows the second line until it is lost, drives approximately 140 mm while centering, pivots toward the wall, and advances until a bump switch is pressed or the 650 mm travel limit is reached. It then reverses and pivots toward the exit. |
| Stop bar and prescribed maneuvers | Romi follows the line to a stop bar, then executes a sequence of estimated-distance drives and IMU-based pivots. The nominal turn commands include approximately 82-degree turns. |
| Loop and final section | After traveling at least 125 mm in the reference-following state and detecting a line, Romi captures a reference heading. It continues until it has traveled at least π × 375 mm since capture and returned within 5 degrees of that heading while detecting the line. It drives 150 mm, follows the final line, and responds to line loss with a 45-degree turn, a 390 mm reverse, and a final 45-degree turn. |

Distances and angles above are programmed thresholds, not measurements of completed course performance. Unexpected bump events outside the wall-contact and reverse-from-wall states trigger a motor disable and abort.

### Course Strategy

The annotated track highlights selected navigation decisions. Numbered locations are approximate and connect the course features to the strategy described.

<p align="center">
  <img src="assets/course_layout_navigation.png" alt="Annotated course map marking lane change, garage, wall, stop bar, loop, and slalom" width="850"><br>
  <em>Course layout and selected navigation decisions.</em>
</p>

### Mission State Machine

The state diagram below shows how `Mastermind` sequences the mission and responds to transition conditions. Lane departure and return are handled within the lane-change state. Line following, centering, and the garage pivot are handled within the garage-entry state. The maneuver angles shown in the diagram are nominal; the implementation uses tuned turn thresholds.

<p align="center">
  <a href="assets/task_mastermind.webp"><img src="assets/task_mastermind.webp" alt="Mastermind mission state diagram showing state transitions, conditions, and abort behavior" width="720"></a><br>
  <em>Mastermind mission state machine. Select the diagram to view it at full resolution.</em>
</p>

## System Architecture

`main.py` initializes the hardware and shared variables, loads or obtains sensor calibration, and starts the cooperative scheduler. The mission task writes left and right wheel-speed requests to shared cells; each motor task reads its request and drives its own motor. The code schedules these tasks as follows:

| Task | Period | Priority | Purpose |
| --- | ---: | ---: | --- |
| Right motor | 20 ms | 1 | Encoder sampling, PI control, motor command, and observer update |
| Left motor | 20 ms | 1 | Encoder sampling, PI control, motor command, and observer update |
| Mastermind | 40 ms | 2 | Mission sequencing and wheel-speed requests |
| Bump switches | 30 ms | 3 | Manage switch debounce; an interrupt callback places events in a queue |
| Blue button | 25 ms | 2 | Debounce the mission-start button |

The task diagram below shows the configured periods and priorities, together with the shared wheel setpoints, motor-active flags, observer estimates, mission state, and bump-event queue. Mastermind writes the wheel setpoints and receives estimated wheel velocities from the motor tasks. Both Mastermind and the individual motor task can write that motor’s active flag; the motor task reads the flag. The motor tasks also receive the shared arguments listed below the diagram, including parameters retained for standalone tests.

<p align="center">
  <a href="assets/task_diagram.png"><img src="assets/task_diagram.png" alt="Task diagram showing the scheduler tasks, periods, priorities, and shared variables" width="720"></a><br>
  <em>Task architecture. Select the diagram to view it at full resolution.</em>
</p>

These are configured periods; actual execution time and performance require scheduler profiling on the hardware.

## Control Design and Implementation

The cascaded controller diagram below shows the relationship between the outer steering logic and the inner motor-velocity loops. The line sensor and IMU provide feedback for the navigation mode in use, while the motor loops track the resulting wheel-speed requests.

<p align="center">
  <a href="assets/cascaded_control_observer_feedback.png"><img src="assets/cascaded_control_observer_feedback.png" alt="Cascaded control diagram showing the inner motor velocity loop and outer line sensor and IMU feedback paths" width="720"></a><br>
  <em>Cascaded control structure. Select the diagram to view it at full resolution.</em>
</p>

In the inner loop, the encoder provides wheel position to the observer, which also receives the limited motor-voltage command. The observer-estimated velocity is fed back to the PI controller. `TaskMastermind` selects the outer feedback used for each mission state.

### Line Sensing and Steering

The line sensor samples and averages 13 analog channels. Black and white calibration values normalize each channel, and a weighted centroid estimates line position relative to the array center. The mission task uses that centroid to adjust the wheel speeds around a baseline:

```python
delta = kp_line * centroid
left_setpoint = min(max_speed, max(0.0, base_speed - delta))
right_setpoint = min(max_speed, max(0.0, base_speed + delta))
```

A line offset changes the relative wheel speeds, steering the robot back toward the line. The active mission uses a line gain of 1.2 in its line-following states. The sensor also detects a stop bar when at least 12 channels exceed the configured dark threshold. When the centroid is unavailable, the response depends on the mission state: for example, line loss triggers garage centering in one state and the final maneuver in another.

### Wheel-speed PI Control

Each wheel has its own motor task and PI controller. The mission task supplies a wheel-speed setpoint in rad/s; the motor task converts encoder counts to angular position and velocity using 1,440 counts per revolution. The motor task supplies the **observer-estimated wheel velocity** `v_est` to the PI controller:

```python
self._requested_voltage = self._closedloop.update(current_setpoint, v_est, current_p_gain, current_i_gain)
```

The controller computes velocity error and uses both present and accumulated error to request a motor voltage:

$$
e_k = \Omega_{\mathrm{sp},k} - \hat{\Omega}_k,
\qquad
u_{\mathrm{req},k} = K_p e_k + K_{i,s} I_k
$$

Here, $\hat{\Omega}_k$ is the observer velocity estimate available at the start of the motor-task update. The proportional term reacts to the current error; the integral term addresses persistent error. The requested voltage is limited to the motor driver's operating range:

$$
u_k = \mathrm{sat}_{[u_{\min},u_{\max}]}\left(u_{\mathrm{req},k}\right)
$$

When the requested voltage exceeds the available range, continuing to accumulate error in the same direction can produce integral windup and delay recovery. Conditional integration holds the accumulator in that case while allowing it to update when the error drives the command back toward the available range:

$$
I_{k+1} =
\begin{cases}
I_k + e_k, & (u_{\mathrm{req},k}-u_k)e_k \leq 0,\\
I_k, & (u_{\mathrm{req},k}-u_k)e_k > 0.
\end{cases}
$$

The command uses the current accumulator before this update. The code sums errors without explicitly multiplying by the sample interval, so $K_{i,s}$ is a per-sample gain. The configured values are $K_p=0.5$ and $K_{i,s}=0.08$ at a nominal 20 ms task period. The limited voltage is converted to a signed PWM duty cycle using `100 * voltage / 7.2`.

### Motor Observer and Distance Estimation

#### Why use an observer?

At low wheel speeds, encoder position changes by only a small number of counts between samples. Calculating velocity from the change in position over one 20 ms motor-task period can therefore produce a quantized, fluctuating signal. The observer combines encoder position with a motor model and the limited voltage command to estimate velocity without relying solely on the sample-to-sample (finite) difference. Each wheel has its own observer instance, so the two estimates evolve independently.

The motor model used as the basis for the observer approximates each wheel motor as a first-order system:

$$
\dot{\Omega} = \frac{K_m V - \Omega}{\tau}
$$

Here, $\Omega$ is wheel angular velocity, $V$ is motor voltage, $K_m$ is the motor constant, and $\tau$ is the motor time constant. Earlier motor characterization yielded $K_m = 3.57\,\mathrm{rad/(s\cdot V)}$ and $\tau = 0.04\,\mathrm{s}$. This simplified model provides a prediction; it does not capture every effect of friction, deadband, loading, or differences between the motors.

The observer augments the motor model with a disturbance state. Its three estimates represent wheel velocity, wheel position, and a disturbance-related acceleration correction. The disturbance term helps account for disagreement between the model and measured behavior; it should not be interpreted as a direct friction measurement. The observer uses the applied, voltage-limited command and encoder position to update its estimates. Its matrices were designed in MATLAB and exported for use with MicroPython's `ulab` library.

Earlier loaded tests showed that observer feedback reduced fluctuations associated with encoder quantization, with a tradeoff between smoother estimates and response lag. In the current mission implementation, the observer estimate supplies the PI feedback and is also published to Mastermind for distance estimation.

#### Observer-feedback test

The plot below shows a loaded right-motor test using observer-estimated velocity for PI feedback at a 12.5 rad/s setpoint, with $K_p = 0.5$ and $K_{i,s} = 0.08$. The estimated velocity approaches the setpoint and appears smoother than the finite-difference velocity, while the lower plot shows the limited voltage command. This loaded, single-motor test validates the observer-feedback design and implementation.

<p align="center">
  <a href="assets/observer_response.webp"><img src="assets/observer_response.webp" alt="Loaded right motor response showing measured and observer-estimated velocity and limited voltage at a 12.5 radians per second setpoint" width="720"></a><br>
  <em>Loaded right-motor response with observer-based PI feedback. Select the plot to view it at full resolution.</em>
</p>

#### Connection to Romi's kinematic model

For a differential-drive robot with wheel radius $r$ and left and right wheel angular velocities $\Omega_L$ and $\Omega_R$, the no-slip kinematic model gives the chassis-center speed:

$$
v = \frac{r}{2}\left(\Omega_L + \Omega_R\right)
$$

The wheel-speed difference determines yaw rate:

$$
\dot{\psi} = \frac{r}{w}\left(\Omega_R - \Omega_L\right)
$$

where $w$ is the wheel track width. In this implementation, Mastermind uses the average observer-estimated wheel velocity and the configured 35 mm wheel radius to integrate signed travel distance. This is an estimate based on the rolling assumption: wheel slip, observer error, and timing error can accumulate, and the code does not reconstruct global `X` and `Y` position from these equations. Heading and yaw-rate measurements for maneuvers come from the IMU.

#### Implementation in the current program

The robot instantiates a separate three-state observer for each motor using the same observer design matrices exported from MATLAB. Each motor task publishes the first observer state as estimated velocity, reads the second as position and the third as disturbance. 

At each motor update, the observer uses the applied voltage and measured encoder position to calculate the next state estimate:

$$
\hat{\mathbf{x}}_{k+1} = A_o\hat{\mathbf{x}}_k + B_o\mathbf{u}_k,
\qquad
\mathbf{u}_k = \begin{bmatrix} V_k & \theta_{\mathrm{meas},k} \end{bmatrix}^{\mathsf{T}}
$$

The implementation performs this matrix operation as follows:

```python
self.inputs[0, 0] = applied_voltage
self.inputs[1, 0] = measured_position
x_next = np.dot(Ao, self.x_hat) + np.dot(Bo, self.inputs)
self.x_hat = x_next
```

The task reads and shares the current stored estimate, uses it for PI feedback, applies the resulting voltage command, and then updates the observer with that command and the current position. The new estimate is available on the next motor-task update. The mission task averages the two published velocity estimates and integrates them using the 35 mm wheel radius:

```python
v_avg_rad_s = 0.5 * (self._L_v_est.value + self._R_v_est.value)
self._trav_dist_mm += v_avg_rad_s * self._wheel_radius * dt
```

The mission resets accumulated distance on state transitions and uses it to decide when to finish distance-based maneuvers.

### Lane change and heading control

During lane-change departure, Romi estimates lateral displacement from average wheel velocity, wheel radius, heading, and elapsed time. It compares the desired yaw rate to the measured IMU yaw rate and applies a proportional differential correction:

```python
self._lc_lat_disp += abs(v_measured_val) * self._wheel_radius * math.sin(abs(psi)) * dt
delta = self._lc_kp_w * (self._lc_sigma * self._lc_w0 - yaw_rate)
self._L_w_sp.value = self._lc_base_w - delta
self._R_w_sp.value = self._lc_base_w + delta
```

After reaching half the configured lane width, the robot commands a turn back toward its reference heading. That phase computes a desired yaw rate proportional to heading error, clips it to the configured maximum, and uses yaw-rate error to adjust wheel speeds. It confirms the new line on three successive mission updates; timeouts abort the maneuver.

For in-place pivots, the mission task compares the magnitude of the change in IMU heading with the target angle. It commands opposite wheel speeds, slows within 22 degrees of the target, and stops when the remaining angle is at most 2 degrees. The pivot routine uses heading for this decision; yaw-rate feedback is used in the lane-change controller described above. For distance-based sections, wheel-speed feedback remains active, but the path is not corrected using line position.

## Results and Validation

### Official Run

The video below shows our official run on the game track, including the robot's autonomous navigation through the course.

<p align="center">
  <video controls preload="metadata" width="400" style="max-width:100%; height:auto;">
    <source src="assets/official_run.mp4" type="video/mp4">
    Your browser does not support embedded video. <a href="assets/official_run.mp4">Open the official run video</a>.
  </video><br>
  <em>Official autonomous run on the game track.</em>
</p>

[Open the official-run video](assets/official_run.mp4)

### Additional Timed Runs

<p>These recordings show two additional timed runs on the game track, demonstrating repeatability.</p>

<p align="center">
  <video controls preload="metadata" width="400">
    <source src="{{ '/assets/timed_trial1.mp4' | relative_url }}" type="video/mp4">
    Your browser does not support embedded video.
  </video>
  <br>
  <em>Timed run 1</em>
</p>

<p align="center">
  <video controls preload="metadata" width="400">
    <source src="{{ '/assets/timed_trial2.mp4' | relative_url }}" type="video/mp4">
    Your browser does not support embedded video.
  </video>
  <br>
  <em>Timed run 2</em>
</p>

## Current Limitations

- **Distance and Heading:** Estimated travel depends on the observer state interpretation, wheel radius, traction, and timing. IMU calibration and heading behavior can affect turns and lane changes. Failure to acquire an accurate reference heading prior to entering the loop section may cause a premature or delayed exit, depending on the accuracy of the accumulated encoder-distance check.
- **Wall Approach:** The mission advances after either a bump event or the 650 mm travel limit, so entering the reverse state alone does not confirm wall contact. However, through repeated testing, it was found that the bump event occurs before the distance limit is reached.
- **Line Sensing:** Line detection depends on calibration and track conditions. The 13-channel IR reflectance sensor array used for line sensing is very sensitive to calibration. Varying contrast or lighting may affect the reliability of the loaded calibration, and may lead to a failed detection of the new line after executing a lane change.

<script type="text/x-mathjax-config">
MathJax.Hub.Config({tex2jax: {inlineMath: [["$", "$"], ["\\(", "\\)"]]}});
</script>
<script defer src="https://cdn.jsdelivr.net/npm/mathjax@2/MathJax.js?config=TeX-AMS_CHTML"></script>

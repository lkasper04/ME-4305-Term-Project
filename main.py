import pyb
import cotask
import json
import task_share
from ulab import numpy as np
from pyb import Pin, Timer, I2C
from taskmotor import TaskMotor
from motordriver import MotorDriver
from encoder import Encoder
from linesensor import LineSensor
from task_mastermind import Mastermind
from task_button import BlueButtonTask
from line_calibration import save_calibration
from taskswitch import task_switch
from BNO055 import BNO055

# Initializing hardware drivers to use inside task
pwm_tim = Timer(2, freq=20_000)

PINS = (Pin.cpu.C0, Pin.cpu.B1, Pin.cpu.C1, Pin.cpu.C5, Pin.cpu.B0,
        Pin.cpu.A4, Pin.cpu.A7, Pin.cpu.A6, Pin.cpu.C3, Pin.cpu.A0,
        Pin.cpu.C2, Pin.cpu.A1, Pin.cpu.C4)

right_motor = MotorDriver(Pin.cpu.A15, Pin.cpu.B6, Pin.cpu.C7, pwm_tim, 1)
right_encoder = Encoder(Timer(3, period=0xFFFF, prescaler=0), Pin.cpu.B5, Pin.cpu.B4)

left_motor = MotorDriver(Pin.cpu.B3, Pin.cpu.A10, Pin.cpu.C9, pwm_tim, 2)
left_encoder = Encoder(Timer(1, period=0xFFFF, prescaler=0), Pin.cpu.A9, Pin.cpu.A8)

sensor = LineSensor(PINS, Timer(6, freq=5000), Pin.cpu.B13, Pin.cpu.B14)


# Define shared cells for inter-task communication
class Cell1:
    """Shared inter-task Boolean for motor active state"""
    def __init__(self, value=None):
        self.value = value

class Cell2:
    """Shared inter-task value for motor setpoint"""
    def __init__(self, value=None):
        self.value = value

class Cell3:
    """Shared inter-task Boolean for line following state"""
    def __init__(self, value=None):
        self.value = value

class Cell4:
    """Shared inter-task Boolean for IMU active state"""
    def __init__(self, value=None):
        self.value = value

class Cell5:
    """Shared inter-task Boolean for line detected state"""
    def __init__(self, value=None):
        self.value = value

class Cell6:
    """Shared inter-task value for measured / estimated wheel velocity"""
    def __init__(self, value=None):
        self.value = value

class Cell7:
    """Shared inter-task value for straight line, no sensors"""
    def __init__(self, value=None):
        self.value = value

class Cell8:
    """Shared inter-task Boolean for mission active state"""
    def __init__(self, value=None):
        self.value = value


# Initialize shared cell definitions
R_motor_active = Cell1(True)
L_motor_active = Cell1(True)
L_w_sp = Cell2(0.0)
R_w_sp = Cell2(0.0)
Line_active = Cell3(False)
IMU_active = Cell4(False)
Line_detected = Cell5(False)
v_measured = Cell6(0.0)
L_v_est = Cell6(0.0)
R_v_est = Cell6(0.0)
straight_line_active = Cell7(False)
mission_active = Cell8(False)

# Initialize empty / default lists for data sharing between tasks
data = []
line_data = []
duration = []
setpoint = []
baseline_velocity = [5.0]
p_gain = [0.5]
i_gain = [0.08]
line_duration = []
yaw_rate = []
lat_disp = []

# Hard-coded global definitions
channels = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13)
min_span = 10
wheel_radius = 35
sensor_averages = 0
lane_width = 200
auto_time = 0       # ms of line following before an automatic lane change (0 = off)
R_motor_id = 1
L_motor_id = 0

# Instantiate motor, switch, and blue-button tasks
R_mot_task = TaskMotor(
    duration, setpoint, p_gain, i_gain, right_motor, right_encoder,
    R_motor_active, data, Line_active, IMU_active, R_w_sp, v_measured,
    baseline_velocity, straight_line_active, R_motor_id,
    mission_active=mission_active, v_est_out=R_v_est)

L_mot_task = TaskMotor(
    duration, setpoint, p_gain, i_gain, left_motor, left_encoder,
    L_motor_active, data, Line_active, IMU_active, L_w_sp, v_measured,
    baseline_velocity, straight_line_active, L_motor_id,
    mission_active=mission_active, v_est_out=L_v_est)

bump_queue = task_share.Queue('B', 16, thread_protect=True, name="Bump_Queue")
bump_pins = (Pin.cpu.C10, Pin.cpu.C11, Pin.cpu.C12, Pin.cpu.H0)
switch_task = task_switch(bump_queue, bump_pins)

blue_button_task = BlueButtonTask(mission_active=mission_active, pin=Pin.cpu.C13, 
                                  active_low=True, debounce_ms=40,)

def main():
    try:
        with open("line_calibration.json", "r", encoding="utf-8") as file:
            calibration = json.load(file)
    except (OSError, ValueError):
        calibration = {}

    if not calibration:
        sensor.linesensor_on()
        input("place sensors on black, then press enter")
        black = sensor.read_averages().tolist()

        input("place sensors on white, then press enter")
        white = sensor.read_averages().tolist()
        sensor.linesensor_off()
        calibration_list = {"channels": channels, "black": black, "white": white}
        save_calibration("line_calibration.json", calibration_list, channels, min_span)
    else:
        white = calibration["white"]
        black = calibration["black"]

    sensor.white_array = np.array(white)
    sensor.black_array = np.array(black)

    cal_file = "BNO_calibration.json"
    i2c = pyb.I2C(1, pyb.I2C.MASTER)
    imu = BNO055(i2c)

    if not imu.load_calibration(cal_file):
        print("No valid calibration profile found. Starting IMU calibration...")
        imu.calibrate_BNO(cal_file)

    mastermind = Mastermind(
        L_w_sp=L_w_sp,
        R_w_sp=R_w_sp,
        sensor=sensor,
        imu=imu,
        wheel_radius=wheel_radius,
        lane_width=lane_width,
        baseline_velocity=baseline_velocity[-1],
        mission_active=mission_active,
        L_v_est=L_v_est,
        R_v_est=R_v_est,
        bump_queue=bump_queue,
        L_motor_active=L_motor_active,
        R_motor_active=R_motor_active,
        left_motor=left_motor,
        right_motor=right_motor,
    )

    cotask.task_list.append(cotask.Task(
        R_mot_task.run(), name="R_Motor", priority=1, profile=True, period=20))
    cotask.task_list.append(cotask.Task(
        L_mot_task.run(), name="L_Motor", priority=1, profile=True, period=20))
    cotask.task_list.append(cotask.Task(
        mastermind.run(), name="Mastermind", priority=2, profile=True, period=40))
    cotask.task_list.append(cotask.Task(
        switch_task.run(), name="Switches", priority=3, profile=True, period=30))
    cotask.task_list.append(cotask.Task(
        blue_button_task.run(), name="BlueBtn", priority=2, profile=True, period=25))

    try:
        while True:
            cotask.task_list.pri_sched()
    except (KeyboardInterrupt, StopIteration):
        right_motor.disable()
        left_motor.disable()
        print(cotask.task_list.profile())


if __name__ == '__main__':
    main()
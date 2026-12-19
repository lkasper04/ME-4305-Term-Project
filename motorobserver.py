from ulab import numpy as np

# Observer matrices exported from MATLAB. The observer is designed for a single motor, but the same
# observer design applies to both motors.
Ao = np.array([
    [0.60653065971263342, 2.065309143324582, 0.015738773611494665],
    [0.015738773611494662, 0.58436321312817308, 0.00017044905554021347],
    [0, -58.496506993875308, 1],
])
Bo = np.array([
    [1.4046855448258988, -2.065309143324582],
    [0.015212578206964053, 0.41563678687182692],
    [0, 58.496506993875308],
])

class MotorObserver:
    def __init__(self, initial_position):
        # State order: velocity, position, disturbance.
        self.x_hat = np.array([
            [0.0],
            [initial_position],
            [0.0]
        ])

        # Input order: applied voltage, measured position.
        self.inputs = np.array([
            [0.0],
            [initial_position]
        ])

    def update(self, applied_voltage, measured_position):
        self.inputs[0, 0] = applied_voltage
        self.inputs[1, 0] = measured_position

        # Calculate the entire next state using the current state
        x_next = np.dot(Ao, self.x_hat) + np.dot(Bo, self.inputs)

        # Replace the current state only after x_next has been computed
        self.x_hat = x_next
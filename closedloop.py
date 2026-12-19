class ClosedLoop:
    '''Implements closed-loop motor control for Romi's DC motors'''

    def __init__(self, v_min=-7.2, v_max=7.2):
        self.v_min = v_min
        self.v_max = v_max
        self.I = 0.0  # Accumulator state I_k (in rad/s)

    def reset(self):
        self.I = 0.0

    def update(self, setpoint, v_est, kp, ki_s):
        # Velocity error using observer velocity estimate
        e_k = setpoint - v_est

        # Requested voltage using current accumulator I_k
        u_req = kp * e_k + ki_s * self.I

        # Saturate complete requested command
        u_k = max(self.v_min, min(self.v_max, u_req))

        # Saturation residual and conditional anti-windup gate
        r_k = u_req - u_k
        if (r_k * e_k) <= 0.0:
            self.I += e_k

        return u_k
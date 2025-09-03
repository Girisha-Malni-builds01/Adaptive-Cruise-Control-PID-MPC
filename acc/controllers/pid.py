import numpy as np

class PID:
    """PID controller with anti-windup and derivative on measurement."""
    def __init__(self, Kp=0.5, Ki=0.1, Kd=0.2, dt=0.1, u_min=-6.0, u_max=3.0, aw_clamp=True):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.u_min = u_min
        self.u_max = u_max
        self.aw_clamp = aw_clamp
        self.integral = 0.0
        self.prev_meas = None

    def reset(self):
        self.integral = 0.0
        self.prev_meas = None

    def __call__(self, error, meas):
        if self.prev_meas is None:
            dmeas = 0.0
        else:
            dmeas = (meas - self.prev_meas) / self.dt
        self.prev_meas = meas

        u = self.Kp * error + self.Ki * self.integral - self.Kd * dmeas

        u_sat = float(np.clip(u, self.u_min, self.u_max))
        if self.aw_clamp and self.Ki != 0.0:
            if (u == u_sat) or ((u != u_sat) and ((u < self.u_min and error < 0) or (u > self.u_max and error > 0))):
                self.integral += error * self.dt
        else:
            self.integral += error * self.dt

        u = self.Kp * error + self.Ki * self.integral - self.Kd * dmeas
        u = float(np.clip(u, self.u_min, self.u_max))
        return u

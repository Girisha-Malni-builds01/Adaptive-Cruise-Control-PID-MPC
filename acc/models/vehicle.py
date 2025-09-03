import numpy as np

class EgoVehicle:
    """
    Simple longitudinal point-mass discrete-time model.
    State x = [position, velocity]. Control u = acceleration (m/s^2).
    x_{k+1} = A x_k + B u_k, with optional velocity bounds.
    """
    def __init__(self, dt=0.1, v_min=0.0, v_max=55.0, a_min=-6.0, a_max=3.0):
        self.dt = dt
        self.A = np.array([[1.0, dt],
                           [0.0, 1.0]])
        self.B = np.array([[0.5 * dt * dt],
                           [dt]])
        self.v_min = v_min
        self.v_max = v_max
        self.a_min = a_min
        self.a_max = a_max
        self.reset()

    def reset(self, p0=0.0, v0=20.0):
        self.x = np.array([p0, v0], dtype=float)

    @property
    def position(self):
        return float(self.x[0])

    @property
    def velocity(self):
        return float(self.x[1])

    def step(self, u):
        u = float(np.clip(u, self.a_min, self.a_max))
        self.x = self.A @ self.x + self.B.flatten() * u
        self.x[1] = np.clip(self.x[1], self.v_min, self.v_max)
        return self.x.copy(), u

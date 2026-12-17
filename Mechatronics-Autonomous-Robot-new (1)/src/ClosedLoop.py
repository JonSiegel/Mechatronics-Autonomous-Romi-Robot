from ulab import numpy as np
class ClosedLoop:
    def __init__(self, Kp, Ki, Vmin, Vmax, dt):
        self._Kp = Kp
        self._Vmin = Vmin
        self._Vmax = Vmax
        self._Ki = Ki
        self._dt = dt
        self.integral = 0
        self.Ki_sample = 0

    def reset(self):
        self.integral = 0

    def update(self, set, measured):
        error = set - measured
        self.Ki_sample = self._Ki * self._dt
        u_req = self._Kp * error + self.Ki_sample * self.integral
        V_sat = min(self._Vmax, max(u_req, self._Vmin))  # Clamp V_adj between Vmin and Vmax
        r_k = u_req - V_sat

        if (r_k*error <= 0):
            self.integral += error

        return V_sat  # Return as a duty cycle


class Observer:
    def __init__(self, Ao, Bo):
        self._Ao = np.array(Ao)
        self._Bo = np.array(Bo)

        if self._Ao.shape != (3, 3):
            raise ValueError("Ao must be 3x3")
        if self._Bo.shape != (3, 2):
            raise ValueError("Bo must be 3x2")

        self.x = np.zeros(3)
        self.x_next = np.zeros(3)
        self.w = np.zeros(2)

    def reset(self, position=0.0):
        self.x[0]  = 0.0
        self.x[1]  = position
        self.x[2]  = 0.0

        for j in range(3):
            self.x_next[j] = self.x[j]

        self.w[0] = 0.0
        self.w[1] = position

    @property
    def position(self):
        return self.x[1] #units of rad

    @property
    def velocity(self):
        return self.x[0] #units of rad/s

    @property
    def disturbance(self):
        return self.x[2] #units of rad/s^2

    def update(self, voltage, position):
        self.w[0] = voltage
        self.w[1] = position

        self.x_next = np.dot(self._Ao, self.x) + np.dot(self._Bo, self.w)

        self.x[:] = self.x_next
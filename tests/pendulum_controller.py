import numpy as np


class UprightPD:
    """Holds the pole leaning 0.1 rad (it needs torque to stay there). stop=True keeps doing the same (a stable controlled stop)."""

    def __init__(self, model, config_dir, kp=60.0, kd=8.0):
        self.kp, self.kd = kp, kd

    def reset(self, model, data):
        pass

    def step(self, model, data, t, stop):
        return np.array([self.kp * (0.1 - data.qpos[0]) - self.kd * data.qvel[0]])

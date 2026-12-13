"""Template: wrap YOUR controller so faultcheck can drive it.

faultcheck calls three things:
  __init__(model, config_dir, **args)   once; load your policy / gains here
  reset(model, data)                     at the start of every run; clear any memory (LSTM state etc.)
  step(model, data, t, stop) -> ctrl     every simulation step; return one torque per actuator

`stop` becomes True the moment a fault is detected when the reaction is
controlled_stop or delayed_stop. Do what your robot is meant to do then:
zero the velocity command, sit down, crouch. That behaviour is what gets tested.

Your code and model never leave your machine.
"""
import numpy as np


class MyController:
    def __init__(self, model, config_dir, **args):
        self.nu = model.nu
        # e.g. self.policy = torch.jit.load(os.path.join(config_dir, args["policy"]))

    def reset(self, model, data):
        pass

    def step(self, model, data, t, stop):
        if stop:
            pass  # your controlled-stop behaviour here
        return np.zeros(self.nu)  # replace with your torques

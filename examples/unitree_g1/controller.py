"""Unitree G1 (12-DoF legs) running Unitree's open pretrained walking policy.

Files come from github.com/unitreerobotics/unitree_rl_gym (BSD-3-Clause); run fetch_assets.py first.
stop=True sets the velocity command to zero, so the policy brings the walk to a controlled stop.
"""
import os

import mujoco
import numpy as np
import torch
import yaml


def _gravity(q):
    w, x, y, z = q
    return np.array([2 * (-z * x + w * y), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)])


class G1Policy:
    def __init__(self, model, config_dir, assets="assets/unitree_rl_gym", command=(0.5, 0.0, 0.0)):
        root = os.path.join(config_dir, assets)
        c = yaml.safe_load(open(os.path.join(root, "deploy/deploy_mujoco/configs/g1.yaml")))
        self.policy = torch.jit.load(os.path.join(root, "deploy/pre_train/g1/motion.pt"))
        self.dec = c["control_decimation"]
        self.dt = model.opt.timestep
        self.kp = np.array(c["kps"], np.float32)
        self.kd = np.array(c["kds"], np.float32)
        self.default = np.array(c["default_angles"], np.float32)
        self.cmd = np.array(command, np.float32)
        self.cmd_scale = np.array(c["cmd_scale"], np.float32)
        self.c = c
        self.n = c["num_actions"]

    def reset(self, model, data):
        self.policy.hidden_state.zero_()   # the policy is an LSTM: clear its memory every episode
        self.policy.cell_state.zero_()
        self.action = np.zeros(self.n, np.float32)
        self.target = self.default.copy()
        self.obs = np.zeros(self.c["num_obs"], np.float32)
        self.k = 0

    def step(self, model, data, t, stop):
        if self.k > 0 and self.k % self.dec == 0:
            c, n, o = self.c, self.n, self.obs
            cmd = np.zeros(3, np.float32) if stop else self.cmd
            phase = (self.k * self.dt) % 0.8 / 0.8
            o[:3] = data.qvel[3:6] * c["ang_vel_scale"]
            o[3:6] = _gravity(data.qpos[3:7])
            o[6:9] = cmd * self.cmd_scale
            o[9:9 + n] = data.qpos[7:] - self.default
            o[9 + n:9 + 2 * n] = data.qvel[6:] * c["dof_vel_scale"]
            o[9 + 2 * n:9 + 3 * n] = self.action
            o[9 + 3 * n:9 + 3 * n + 2] = [np.sin(2 * np.pi * phase), np.cos(2 * np.pi * phase)]
            with torch.no_grad():
                self.action = self.policy(torch.from_numpy(o).unsqueeze(0)).numpy().squeeze()
            self.target = self.action * c["action_scale"] + self.default
        self.k += 1
        return (self.target - data.qpos[7:]) * self.kp - data.qvel[6:] * self.kd

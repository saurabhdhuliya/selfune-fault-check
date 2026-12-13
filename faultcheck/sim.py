"""Run one fault episode in MuJoCo and say whether the robot fell.

Reactions (what the joint drives do after the fault):
  none             no fault (baseline)
  torque_off       faulted actuators output zero torque (Safe Torque Off, stop category 0)
  hold             faulted actuators hold their joint angles at the fault instant (PD on the drive)
  controlled_stop  power stays on; the controller is told to stop (stop=True) and drives every actuator
  delayed_stop     faulted actuators output zero torque for `delay` seconds, then the controller's
                   controlled stop takes over (how fast must the drive react?)

v0.1 supports torque-controlled actuators (MuJoCo <motor>), which is what most learned humanoid
and legged policies use.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

REACTIONS = ("none", "torque_off", "hold", "controlled_stop", "delayed_stop")


@dataclass
class FallRule:
    body: str                 # body whose height/tilt decides a fall (e.g. pelvis, torso)
    min_height: float         # metres; below this the robot is on the floor
    max_tilt_deg: float = 60.0


@dataclass
class Episode:
    reaction: str
    fault_time: float
    fault_actuators: list[int]
    delay: float = 0.0
    after_fault: float = 4.0
    hold_kp: float | list[float] = 150.0     # scalar, or one value per actuator in the model
    hold_kd: float | list[float] = 4.0


@dataclass
class Result:
    reaction: str
    fault_time: float
    delay: float
    fallen: bool
    fell_before_fault: bool
    time_to_fall: float | None
    min_height: float
    max_tilt_deg: float
    trace: list = field(default_factory=list)   # (t, height, tilt_deg)


def check_torque_actuators(model: mujoco.MjModel, ids) -> None:
    for a in ids:
        if model.actuator_trntype[a] != mujoco.mjtTrn.mjTRN_JOINT:
            raise ValueError(f"actuator {model.actuator(a).name!r} does not drive a joint")
        if model.actuator_biastype[a] != mujoco.mjtBias.mjBIAS_NONE or model.actuator_gaintype[a] != mujoco.mjtGain.mjGAIN_FIXED:
            raise ValueError(f"actuator {model.actuator(a).name!r} is not a torque <motor> actuator; "
                             "v0.1 supports torque-controlled actuators only")


def tilt_deg(data: mujoco.MjData, body_id: int) -> float:
    zz = float(data.xmat[body_id][8])          # body z-axis projected on world z
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def run_episode(model: mujoco.MjModel, controller, fall: FallRule, ep: Episode,
                keyframe: str | None = None, trace_every: float = 0.02) -> Result:
    if ep.reaction not in REACTIONS:
        raise ValueError(f"unknown reaction {ep.reaction!r}; use one of {REACTIONS}")
    data = mujoco.MjData(model)
    if keyframe:
        mujoco.mj_resetDataKeyframe(model, data, model.key(keyframe).id)
    mujoco.mj_forward(model, data)
    controller.reset(model, data)

    body = model.body(fall.body).id
    fa = np.array(ep.fault_actuators, dtype=int)
    jnt = model.actuator_trnid[fa, 0]
    qadr, vadr = model.jnt_qposadr[jnt], model.jnt_dofadr[jnt]
    kp = np.broadcast_to(np.asarray(ep.hold_kp, dtype=float), (model.nu,))[fa]
    kd = np.broadcast_to(np.asarray(ep.hold_kd, dtype=float), (model.nu,))[fa]

    dt = model.opt.timestep
    steps = int(round((ep.fault_time + ep.after_fault) / dt))
    every = max(1, int(round(trace_every / dt)))
    hold_q = None
    fallen_at = None
    min_h, max_tl = float("inf"), 0.0
    trace = []
    for k in range(steps):
        t = k * dt
        faulted = ep.reaction != "none" and t >= ep.fault_time
        stop = faulted and ep.reaction in ("controlled_stop", "delayed_stop")
        ctrl = np.asarray(controller.step(model, data, t, stop), dtype=float)
        if faulted:
            if hold_q is None:
                hold_q = data.qpos[qadr].copy()
            if ep.reaction == "torque_off":
                ctrl[fa] = 0.0
            elif ep.reaction == "hold":
                ctrl[fa] = kp * (hold_q - data.qpos[qadr]) - kd * data.qvel[vadr]
            elif ep.reaction == "delayed_stop" and t < ep.fault_time + ep.delay:
                ctrl[fa] = 0.0
        data.ctrl[:] = ctrl
        mujoco.mj_step(model, data)
        h = float(data.xpos[body][2])
        tl = tilt_deg(data, body)
        min_h, max_tl = min(min_h, h), max(max_tl, tl)
        if fallen_at is None and (h < fall.min_height or tl > fall.max_tilt_deg):
            fallen_at = t + dt
        if k % every == 0:
            trace.append((round(t, 4), round(h, 4), round(tl, 2)))
    before = fallen_at is not None and fallen_at < ep.fault_time
    return Result(ep.reaction, ep.fault_time, ep.delay, fallen_at is not None, before,
                  None if fallen_at is None else round(fallen_at - ep.fault_time, 4),
                  round(min_h, 4), round(max_tl, 2), trace)

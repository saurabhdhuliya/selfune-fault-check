"""Load a config, run the fault sweep, and compute fall rates and the reaction-time limit."""
from __future__ import annotations

import importlib
import os
import statistics
import sys
import time
from dataclasses import asdict

import mujoco
import yaml

from .sim import Episode, FallRule, check_torque_actuators, run_episode

DEFAULT_REACTIONS = ["torque_off", "hold", "controlled_stop"]
DEFAULT_DELAYS_MS = [0, 50, 100, 150, 200, 250, 300, 400, 500]


def load_config(path: str) -> dict:
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    cfg["_dir"] = os.path.dirname(os.path.abspath(path))
    for key in ("model", "controller", "fall"):
        if key not in cfg:
            raise ValueError(f"config is missing '{key}'")
    return cfg


def resolve(cfg: dict, p: str) -> str:
    return p if os.path.isabs(p) else os.path.normpath(os.path.join(cfg["_dir"], p))


def load_controller(cfg: dict, model: mujoco.MjModel):
    spec = cfg["controller"]["class"]
    mod_name, cls_name = spec.split(":")
    if cfg["_dir"] not in sys.path:
        sys.path.insert(0, cfg["_dir"])
    cls = getattr(importlib.import_module(mod_name), cls_name)
    args = dict(cfg["controller"].get("args") or {})
    return cls(model=model, config_dir=cfg["_dir"], **args)


def fault_scopes(cfg: dict, model: mujoco.MjModel) -> dict[str, list[int]]:
    scopes = cfg.get("faults") or {"all_actuators": "all"}
    out = {}
    for name, acts in scopes.items():
        if acts == "all":
            ids = list(range(model.nu))
        else:
            ids = [model.actuator(a).id if isinstance(a, str) else int(a) for a in acts]
        check_torque_actuators(model, ids)
        out[name] = ids
    return out


def run_check(cfg: dict, phases: int | None = None, reaction_time: bool = True, log=print) -> dict:
    model = mujoco.MjModel.from_xml_path(resolve(cfg, cfg["model"]))
    if "timestep" in cfg:
        model.opt.timestep = float(cfg["timestep"])
    controller = load_controller(cfg, model)
    fall = FallRule(**cfg["fall"])
    tm = cfg.get("timing", {})
    warmup, cycle = float(tm.get("warmup", 3.0)), float(tm.get("cycle", 1.0))
    n = int(phases or tm.get("phases", 20))
    after = float(tm.get("after_fault", 4.0))
    hold = cfg.get("hold", {})
    kp, kd = hold.get("kp", 150.0), hold.get("kd", 4.0)
    key = cfg.get("keyframe")
    fault_times = [round(warmup + i * cycle / n, 4) for i in range(n)]
    scopes = fault_scopes(cfg, model)
    started = time.time()

    def ep(reaction, ft, acts, delay=0.0):
        return run_episode(model, controller, fall,
                           Episode(reaction, ft, acts, delay, after, kp, kd), keyframe=key)

    # 1. baseline: the robot must run the whole window without falling, or the check means nothing
    base = ep("none", warmup + cycle, list(range(model.nu)))
    log(f"baseline (no fault): {'FELL' if base.fallen else 'ok'}, min height {base.min_height} m")
    if base.fallen:
        raise SystemExit("The robot falls with no fault. Fix the controller or fall rule before running the check.")

    runs, rates = [], {}
    # 2. each reaction at every fault moment across one cycle
    for scope, acts in scopes.items():
        for reaction in cfg.get("reactions", DEFAULT_REACTIONS):
            rs = [ep(reaction, ft, acts) for ft in fault_times]
            falls = [r for r in rs if r.fallen and not r.fell_before_fault]
            ttf = [r.time_to_fall for r in falls]
            rates[f"{scope}/{reaction}"] = {
                "scope": scope, "reaction": reaction, "runs": len(rs), "falls": len(falls),
                "fall_rate": round(len(falls) / len(rs), 4),
                "median_time_to_fall_s": round(statistics.median(ttf), 3) if ttf else None,
                "fastest_fall_s": round(min(ttf), 3) if ttf else None,
            }
            runs += [{"scope": scope, **{k: v for k, v in asdict(r).items() if k != "trace"}} for r in rs]
            log(f"{scope:>16} {reaction:<16} falls {len(falls)}/{len(rs)}")

    # 3. reaction-time limit: torque lost for `delay`, then controlled stop
    limits = {}
    if reaction_time:
        delays = (cfg.get("reaction_time") or {}).get("delays_ms", DEFAULT_DELAYS_MS)
        for scope, acts in scopes.items():
            curve, all_fall_streak = [], 0
            for ms in sorted(delays):
                rs = [ep("delayed_stop", ft, acts, ms / 1000) for ft in fault_times]
                nf = sum(r.fallen and not r.fell_before_fault for r in rs)
                curve.append({"delay_ms": ms, "falls": nf, "runs": len(rs), "fall_rate": round(nf / len(rs), 4)})
                runs += [{"scope": scope, **{k: v for k, v in asdict(r).items() if k != "trace"}} for r in rs]
                log(f"{scope:>16} delay {ms:>4} ms  falls {nf}/{len(rs)}")
                all_fall_streak = all_fall_streak + 1 if nf == len(rs) else 0
                if all_fall_streak >= 2:
                    break
            safe = None
            for c in curve:
                if c["falls"]:
                    break
                safe = c["delay_ms"]
            first_fail = next((c["delay_ms"] for c in curve if c["falls"]), None)
            limits[scope] = {"safe_up_to_ms": safe, "first_fall_at_ms": first_fail, "curve": curve}

    return {
        "tool": "selfune-fault-check 0.1.0",
        "model": cfg["model"], "controller": cfg["controller"]["class"],
        "fall_rule": asdict(fall), "timestep_s": model.opt.timestep,
        "fault_moments": fault_times, "cycle_s": cycle, "after_fault_s": after,
        "scopes": {k: [model.actuator(a).name for a in v] for k, v in scopes.items()},
        "baseline": {"fallen": base.fallen, "min_height": base.min_height},
        "reactions": rates, "reaction_time_limit": limits,
        "runtime_s": round(time.time() - started, 1), "runs": runs,
    }

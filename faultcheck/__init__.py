"""selfune-fault-check: what does your robot do when a joint drive faults?"""
from .check import load_config, run_check
from .sim import Episode, FallRule, run_episode

__version__ = "0.1.0"
__all__ = ["load_config", "run_check", "Episode", "FallRule", "run_episode"]

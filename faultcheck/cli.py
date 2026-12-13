"""faultcheck run CONFIG --out DIR [--phases N] [--no-reaction-time]"""
from __future__ import annotations

import argparse
import sys

from .check import load_config, run_check
from .report import write_all


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="faultcheck",
                                 description="Inject joint-drive faults into a MuJoCo robot and measure what makes it fall.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="run the fault check")
    r.add_argument("config")
    r.add_argument("--out", default="faultcheck-results")
    r.add_argument("--phases", type=int, help="fault moments per cycle (overrides config)")
    r.add_argument("--no-reaction-time", action="store_true", help="skip the reaction-time sweep")
    a = ap.parse_args(argv)
    cfg = load_config(a.config)
    res = run_check(cfg, phases=a.phases, reaction_time=not a.no_reaction_time)
    files = write_all(res, a.out)
    print(f"\nwrote {', '.join(files)} to {a.out}/  ({res['runtime_s']} s)")
    for v in res["reactions"].values():
        print(f"  {v['scope']:>16} {v['reaction']:<16} falls {v['falls']}/{v['runs']}")
    for sc, lim in res["reaction_time_limit"].items():
        print(f"  {sc:>16} reaction-time limit: no falls up to {lim['safe_up_to_ms']} ms")
    return 0


if __name__ == "__main__":
    sys.exit(main())

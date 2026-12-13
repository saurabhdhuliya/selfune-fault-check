"""Write summary.json, runs.csv, charts and a plain-language report.md."""
from __future__ import annotations

import csv
import json
import os

COLORS = {"torque_off": "#d6453d", "hold": "#e8963a", "controlled_stop": "#3d9a4a", "none": "#888888"}
LABELS = {"torque_off": "Torque off (STO)", "hold": "Freeze joints (hold)",
          "controlled_stop": "Controlled stop, power on", "delayed_stop": "Torque lost, then controlled stop"}


def write_all(res: dict, out: str) -> list[str]:
    os.makedirs(out, exist_ok=True)
    runs = res.get("runs", [])
    summary = {k: v for k, v in res.items() if k != "runs"}
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    if runs:
        with open(os.path.join(out, "runs.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(runs[0].keys()))
            w.writeheader()
            w.writerows(runs)
    files = ["summary.json", "runs.csv"]
    files += charts(summary, out)
    with open(os.path.join(out, "report.md"), "w", encoding="utf-8") as f:
        f.write(markdown(summary))
    return files + ["report.md"]


def charts(s: dict, out: str) -> list[str]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    made = []
    scopes = list(s["scopes"])
    reactions = sorted({v["reaction"] for v in s["reactions"].values()},
                       key=lambda r: list(COLORS).index(r) if r in COLORS else 9)
    if reactions:
        fig, ax = plt.subplots(figsize=(1.8 + 2.2 * len(scopes), 4))
        w = 0.8 / len(reactions)
        for i, r in enumerate(reactions):
            xs = [j + (i - (len(reactions) - 1) / 2) * w for j in range(len(scopes))]
            ys = [s["reactions"][f"{sc}/{r}"]["fall_rate"] * 100 for sc in scopes]
            ax.bar(xs, ys, w, color=COLORS.get(r, "#555"), label=LABELS.get(r, r))
            for x, y in zip(xs, ys):
                ax.text(x, y + 2, f"{y:.0f}%", ha="center", fontsize=8)
        ax.set_xticks(range(len(scopes)), scopes)
        ax.set_ylim(0, 112)
        ax.set_ylabel("falls (% of fault moments)")
        ax.set_title("What happens after a joint-drive fault")
        ax.legend(frameon=False, fontsize=8)
        ax.spines[["top", "right"]].set_visible(False)
        plt.tight_layout()
        plt.savefig(os.path.join(out, "fall_rates.png"), dpi=150)
        plt.close(fig)
        made.append("fall_rates.png")
    if s.get("reaction_time_limit"):
        fig, ax = plt.subplots(figsize=(8, 4))
        for sc, lim in s["reaction_time_limit"].items():
            ax.plot([c["delay_ms"] for c in lim["curve"]], [c["fall_rate"] * 100 for c in lim["curve"]],
                    "o-", lw=2, label=f"{sc} (safe up to {lim['safe_up_to_ms']} ms)")
        ax.set_xlabel("time from fault until controlled stop takes over (ms)")
        ax.set_ylabel("falls (% of fault moments)")
        ax.set_ylim(-3, 105)
        ax.set_title("How fast must the drive react?")
        ax.legend(frameon=False, fontsize=9)
        ax.spines[["top", "right"]].set_visible(False)
        plt.tight_layout()
        plt.savefig(os.path.join(out, "reaction_time.png"), dpi=150)
        plt.close(fig)
        made.append("reaction_time.png")
    return made


def markdown(s: dict) -> str:
    L = ["# Fault check report", "",
         f"Model `{s['model']}`, controller `{s['controller']}`, timestep {s['timestep_s']} s.",
         f"Fall = `{s['fall_rule']['body']}` below {s['fall_rule']['min_height']} m "
         f"or tilted more than {s['fall_rule']['max_tilt_deg']} degrees.",
         f"{len(s['fault_moments'])} fault moments spread over one {s['cycle_s']} s cycle; "
         f"each run continues {s['after_fault_s']} s after the fault.", "",
         f"Baseline with no fault: {'FELL (results not valid)' if s['baseline']['fallen'] else 'did not fall'}.", "",
         "## Fall rate by reaction", "", "| Fault scope | Reaction | Falls | Median time to fall |", "|---|---|---|---|"]
    for v in s["reactions"].values():
        t = f"{v['median_time_to_fall_s']} s" if v["median_time_to_fall_s"] is not None else "-"
        L.append(f"| {v['scope']} | {LABELS.get(v['reaction'], v['reaction'])} | {v['falls']}/{v['runs']} | {t} |")
    if s.get("reaction_time_limit"):
        L += ["", "## Reaction-time limit", "",
              "Torque is lost on the faulted actuators, then after a delay the controller's controlled stop takes over.", "",
              "| Fault scope | No falls up to | First falls at |", "|---|---|---|"]
        for sc, lim in s["reaction_time_limit"].items():
            L.append(f"| {sc} | {lim['safe_up_to_ms']} ms | {lim['first_fall_at_ms']} ms |")
    L += ["", "## Read this before using the numbers", "",
          "- Simulation only. The result holds for this model, this controller, this speed and these fault moments.",
          "- `controlled_stop` assumes the faulted drives can still deliver torque after the fault. "
          "That is a requirement on the drive electronics, not a given.",
          "- A fault that also takes out the controller, the bus or the power supply is not modelled.",
          "- Check the baseline line above: if the robot falls with no fault, nothing else in this report is valid.", ""]
    return "\n".join(L)

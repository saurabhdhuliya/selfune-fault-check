# selfune-fault-check

**What does your walking robot do when a joint drive faults?**

Most joint-drive chips define the safe state after a fault as Safe Torque Off: cut motor power and let the motor coast. That's fine for a conveyor belt. On a legged robot it means a fall.

This tool injects joint-drive faults into your robot in MuJoCo, at many moments across a gait cycle, and tells you:

1. **Fall rate per fault reaction:** torque off, freeze the joints, or a controlled stop with power on
2. **The reaction-time limit:** how fast the drive must hand over to a controlled stop before the robot can't be saved

You run it on your own machine with your own model and controller. Nothing is uploaded anywhere.

Results page: [huggingface.co/spaces/saurabhdhuliya/robot-fault-check](https://huggingface.co/spaces/saurabhdhuliya/robot-fault-check)

![Same fault, three reactions](docs/safe_state_divergence.gif)

## Result on the Unitree G1 (included example)

Unitree's open G1 model and its open walking policy, walking at 0.5 m/s, with a fault at 20 moments across one gait cycle:

| Fault | Torque off | Freeze joints | Controlled stop, power on |
|---|---|---|---|
| Both legs | 20/20 fell, median 0.28 s | 20/20 fell, median 0.85 s | 0/20 fell |
| Left leg only | 20/20 fell, median 0.75 s | 20/20 fell, median 1.48 s | 0/20 fell |

**Reaction-time limit:** with a both-leg fault, if the controlled stop takes over within **220 ms** the robot never fell. At 240 ms, some runs fell. From 260 ms, every run fell. A left-leg-only fault tolerates up to 260 ms.

<p><img src="docs/fall_rates.png" width="48%"> <img src="docs/reaction_time.png" width="48%"></p>

What this shows: freezing the joints doesn't save a walking robot, because it still has momentum. For a legged robot, "safe" is a behaviour, not a state, and that behaviour needs drives that keep working after the fault.

## Quick start

```bash
pip install -e ".[g1]"                       # mujoco, numpy, pyyaml, matplotlib (+ torch for the G1 policy)
python examples/unitree_g1/fetch_assets.py   # downloads Unitree's G1 model and policy (BSD-3)
faultcheck run examples/unitree_g1/config.yaml --out results
```

The full check takes about 80 seconds on a laptop CPU. Add `--phases 4 --no-reaction-time` for a 10-second smoke test.

Output in `results/`: `report.md` (plain-language results and limits), `summary.json`, `runs.csv` (every run), `fall_rates.png`, `reaction_time.png`.

## Run it on your robot

1. Copy `examples/your_robot/`.
2. In `config.yaml`, set your MJCF scene, the body that decides a fall (usually the pelvis or torso), the fall height, your gait cycle length, and which actuators fault together.
3. In `controller.py`, wrap your controller in three methods:

```python
class MyController:
    def __init__(self, model, config_dir, **args): ...   # load your policy or gains
    def reset(self, model, data): ...                     # clear memory at the start of each run
    def step(self, model, data, t, stop) -> ctrl: ...     # one torque per actuator, every sim step
```

`stop` turns True when the fault is detected (for the `controlled_stop` and `delayed_stop` reactions). Put your robot's real fault behaviour there: zero the velocity command, sit down, crouch. That behaviour is what gets tested.

Then: `faultcheck run config.yaml --out results`

**Requirements:** torque-controlled actuators (MuJoCo `<motor>`), which is what most learned humanoid and legged policies use. Position actuators are refused with a clear error.

## Reactions tested

| Reaction | What the faulted drives do |
|---|---|
| `torque_off` | Output zero torque (IEC 61800-5-2 STO, IEC 60204-1 stop category 0) |
| `hold` | Hold their joint angles at the fault instant, power on |
| `controlled_stop` | Power stays on; your controller is told `stop=True` and drives every joint |
| `delayed_stop` | Zero torque for a set delay, then the controlled stop takes over (used for the reaction-time limit) |

## Limits

- **Simulation only.** A result holds for that model, controller, speed and set of fault moments. Check it on hardware before relying on it.
- **`controlled_stop` assumes the faulted drives still deliver torque.** That's a requirement on the drive electronics (fail-operational), not something you get for free.
- **Not modelled:** faults that also take out the controller, the bus or the power supply; partial torque loss; sensor faults.
- **Baseline check:** the tool first runs your robot with no fault. If it falls, the check stops, because nothing after that would mean anything.

## Background

- TI's Safe Torque Off reference design (TIDA-01599) and Renesas' RZ/T2M functional safety material both define the drive's safe state as torque removed, with the motor coasting.
- ISO/CD 25785-1, the draft safety standard for robots that need active control to stay balanced, is still in committee.
- Agility has written that an early Digit with an external safety controller fell when communication dropped, and that it moved to a category 1 (controlled) stop.

## License

Apache-2.0. See `LICENSE` and `NOTICE`. The G1 example downloads Unitree's files under their BSD-3-Clause license; they aren't included in this repo.

Built by [Saurabh Dhuliya](https://www.linkedin.com/in/saurabh-dhuliya-808769305) at Selfune AI. If you run it on your robot and the numbers surprise you, open an issue or message me.

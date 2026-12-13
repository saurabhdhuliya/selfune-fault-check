# Fault check report

Model `assets/unitree_rl_gym/resources/robots/g1_description/scene.xml`, controller `controller:G1Policy`, timestep 0.002 s.
Fall = `pelvis` below 0.45 m or tilted more than 60 degrees.
20 fault moments spread over one 0.8 s cycle; each run continues 4.0 s after the fault.

Baseline with no fault: did not fall.

## Fall rate by reaction

| Fault scope | Reaction | Falls | Median time to fall |
|---|---|---|---|
| both_legs | Torque off (STO) | 20/20 | 0.276 s |
| both_legs | Freeze joints (hold) | 20/20 | 0.852 s |
| both_legs | Controlled stop, power on | 0/20 | - |
| left_leg_only | Torque off (STO) | 20/20 | 0.752 s |
| left_leg_only | Freeze joints (hold) | 20/20 | 1.476 s |
| left_leg_only | Controlled stop, power on | 0/20 | - |

## Reaction-time limit

Torque is lost on the faulted actuators, then after a delay the controller's controlled stop takes over.

| Fault scope | No falls up to | First falls at |
|---|---|---|
| both_legs | 220 ms | 240 ms |
| left_leg_only | 260 ms | 280 ms |

## Read this before using the numbers

- Simulation only. The result holds for this model, this controller, this speed and these fault moments.
- `controlled_stop` assumes the faulted drives can still deliver torque after the fault. That is a requirement on the drive electronics, not a given.
- A fault that also takes out the controller, the bus or the power supply is not modelled.
- Check the baseline line above: if the robot falls with no fault, nothing else in this report is valid.

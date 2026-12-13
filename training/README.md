# Learning to pick up and shape a cable

The [interactive survey](https://ning-han99.github.io/dom-survey/#theory) runs three controllers in JavaScript. The policy uses the exported weights in [dlo-weights.js](../dlo-weights.js). All motions in the plots come from rolling out the controller in [the rod model](../dlo-engine.js).

## Reproduce the experiment

Run the following commands from the repository root. The published run used Node.js 24, Python 3.12 and NumPy 1.26.4. No network or GPU is required. The scripts write the weights, example archive and evaluation reports into this repository.

```sh
data_dir="$(mktemp -d)"
node training/collect.cjs "$data_dir"
python3 training/train.py "$data_dir"
node training/evaluate.cjs
node --test tests/*.cjs
```

The generator writes native float32 arrays and unsigned 32-bit episode offsets. A ready-to-use [NumPy archive](../downloads/policy-examples.npz) contains training and validation data. The website loads only the weights at runtime. The dataset is downloaded on request.

```python
import numpy as np
data = np.load("downloads/policy-examples.npz")
a, b = data["train_offsets"][:2]
episode = data["train"][a:b]
inputs, actions = episode[:, :18], episode[:, 18:]
```

## Data and supervision

The fixed FEM model uses a 500 mm rod with 18 elements, a 10 mm diameter, a Young’s modulus of 24 MPa, density of 1,000 kg/m³, mass damping of 8 s⁻¹ and gravity. Each control interval is 40 ms. A freely rotating gripper is assigned to each cable end. Both jaws move at most 5 mm per axis per interval during collection.

The split is by episode, with independent random seeds. Training uses 1,400 episodes and 143,684 single-jaw examples. Validation uses 160 episodes and 16,568 examples. Each split has one row per gripper per sampled step, ordered A then B. The offset arrays index the first row of each episode and end with the total row count. Shaping steps are subsampled after step 32.

Half the episodes start with open grippers. A scripted teacher approaches the tips and commands closure when each jaw is within 1.8 mm. The training demonstrations use ideal independent latches. The deployed network retains these weights and sends both decisions to the shared, rate-limited actuator described below.

A full-view Jacobian teacher supplies shaping actions. Three quarters of the shaping episodes mask camera measurements in a vertical strip for the student. The generator varies target poses, opening positions, strip center and width. Some trajectories start away from the standard equilibrium or include a horizontal disturbance. The training script selects the checkpoint with the lowest combined validation loss. See [training.json](training.json) for the seeds, row counts, settings and validation scores.

## Features and policy

The MLP has 18 inputs, two ReLU layers of 32 and 24 units and three outputs. Both grippers use the same weights. The right gripper uses a mirrored horizontal axis. Each example contains the following columns, numbered from zero.

| Columns | Signal |
| --- | --- |
| 0–1 | Contact flags for this jaw and its partner |
| 2–4 | Local X and Y offsets to the supported end and scalar distance during approach |
| 5–8 | Target endpoint offsets from the two gripper encoders during shaping |
| 9–17 | Mean visible X and Y errors and visible fraction in each of three ordered cable segments |
| 18–19 | Teacher X and Y commands in units of 5 mm |
| 20 | Binary close label |

[features()](../dlo-policy.js) scales and clips the inputs and excludes masked samples before averaging. A segment with no measurements has zero residual and zero visibility. The desired equilibrium, including both target ends, is always known. The network predicts two displacements and a close logit. Adam minimizes motion MSE plus 0.04 times the binary cross entropy of the close decision. At deployment, shaping subtracts the network output for zero error with the same visibility to remove steady bias. All methods use the same motion bounds.

## Testing without pre-grasps

[The pickup model](../dlo-pickup.js) adds one shared opening to the four planar motion inputs. The gap starts at 30 mm. Its speed limit is fixed at 35 mm/s for all three methods, or 1.4 mm per 40 ms interval. Each gripper starts at a different position above its assigned tip. The cable rests on two supports.

- Jacobian applies damped least squares to the five position errors with an identity Jacobian for the freely moving grippers. The gain is the feedback gain divided by one plus the squared damping.
- MPC minimizes the sum of squared position errors and a quadratic motion penalty with the selected horizon and terminal weight. The five independent integrator axes use a backward Riccati recursion and rate limits. The controller applies the first move and replans.
- Policy predicts a planar displacement and a close decision for each gripper. The shared opening starts to narrow when both decisions request closure.

Both classical controllers aim for aligned gripper centers and zero opening simultaneously. They can close before reaching the cable. The simulation interpolates the centers when the gap crosses the 10 mm cable diameter. A jaw captures its assigned end within 2.5 mm if seating it is possible within the translation limit. One captured end stops the linked jaws at 10 mm. A closed jaw cannot capture an end by moving over it later. There is no automatic retry. Only two secure contacts release the supports and activate the shape controller. This simplified contact model omits friction and impact forces.

## Reading the results

[evaluation.json](evaluation.json) reports full-shape RMS point error in millimetres. The same 150 new target poses are used in every condition. The camera strip center ranges from −150 to 150 mm and its width ranges from 60 to 300 mm. Initial gripper positions vary across pickup trials. Both grippers start above the two supported ends. All methods see the same start within a trial. The runs use default controller settings with no extra disturbance.

Counts below require a final RMS error at or below 2 mm over all 25 cable points. The pickup row also requires both grasps.

| Test | Jacobian | MPC | Policy |
| --- | ---: | ---: | ---: |
| Full view, 3.2 s | 150 | 150 | 150 |
| Occlusion, 3.2 s | 92 | 96 | 150 |
| No pre-grasp, 4.8 s | 7 | 75 | 150 |

In the pickup trials, Jacobian caught one end 58 times and missed both 85 times. MPC caught one end 62 times and missed both 13 times. Policy captured both ends in every trial. These results depend on the simultaneous closing objective, initial offsets, actuator limit and contact rule. They do not establish a general ranking of the three methods.

In the occlusion trials, hidden measurements, including the endpoints, are excluded from the Jacobian and MPC feedback. Jacobian propagates its commanded gripper pose. MPC predicts from the known start and its own past commands. Only the visible landmarks supply shape errors. The learned policy also has target-relative gripper positions. The evaluator uses the complete cable to score each trace, including the part behind the mask.

These experiments use one simulated rod, known goals and ideal actuators. Performance on hardware and with hidden ungrasped tips remains untested.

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

Half the episodes start with open grippers. Two supports hold the cable until both jaws close. A scripted teacher approaches each end and commands closure within 1.8 mm. The simulated latch requires a close command, a distance of at most 2.5 mm and the ability to reach the tip in one step. Each captured jaw stays closed. There is no grasp search, sliding or contact-force simulation.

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

## Reading the results

[evaluation.json](evaluation.json) reports final RMS point error in millimetres and the number of trials within 2 mm. The same 150 new target poses are used in every condition. Each trial samples a strip center between −150 and 150 mm, a width between 60 and 300 mm and a pair of open gripper positions. The evaluation uses default settings without an additional disturbance. The pre-grasped runs last 3.2 seconds. The pickup runs allow 4.8 seconds.

| Test | Jacobian | MPC | Policy |
| --- | ---: | ---: | ---: |
| Full view | 150 | 150 | 150 |
| Occlusion | 92 | 96 | 150 |
| Occlusion with encoder feedback for all | 150 | 150 | 150 |
| No pre-grasp | — | — | 150 |

The camera visibility mask affects all controllers. By default Jacobian fits the visible shape errors and MPC uses visible rows of a model-based rollout with output correction. Policy also has the target-relative encoder signal. Enabling encoder feedback adds held endpoints to the two baselines whenever the camera cannot see them. This control experiment shows how strongly the available feedback affects the comparison. Policy is unchanged across the two masked conditions.

The two shape controllers require established contacts, so no pickup score is assigned to them. Policy grasped both supported ends in all 150 pickup tests. These are simulation results under ideal encoders, known target ends and simplified contacts. Performance on other materials, occlusions of ungrasped ends and real hardware remains untested.

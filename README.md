# RoboButler: State-Based Pick-and-Place with PPO and SAC

RoboButler is an exploratory reinforcement-learning implementation project for
robotic manipulation with [robosuite](https://robosuite.ai/) and
[Stable-Baselines3](https://stable-baselines3.readthedocs.io/). It trains a
Franka Panda robot to pick up a can and place it in the correct bin.

The project focuses on building and evaluating a complete RL pipeline rather
than proposing a novel learning algorithm. It includes custom Gymnasium
wrappers, parallel training, reproducible multi-seed runs, saved artifacts, and
quantitative evaluation.

## Task setup

- Environment: robosuite `PickPlace`
- Robot: Franka Panda
- Observation: end-effector position, gripper state, object pose, and engineered relative features
- Action space: 4-DoF translation and gripper command
- Algorithms: PPO and SAC
- Training: `SubprocVecEnv` with observation and reward normalization
- Reward: robosuite's shaped reward (`reward_shaping=True`)

## Example trajectory

One of the SAC training runs learned a successful pick-and-place trajectory:

![Franka Panda pick-and-place trajectory](phase1_artifacts/media/pickplace_can_eval.gif)

## Exploratory training results

Both PPO and SAC reliably acquired partial behaviors such as grasping or
lifting in the exploratory runs. Full placement was considerably less stable.
Two of seven SAC training attempts with different configurations produced
placement behavior; this is an exploratory observation, not a statistically
estimated success rate.

![Exploratory PPO and SAC learning curves](phase1_artifacts/media/learning_curves.png)

The plotted curves are representative single runs with different experimental
configurations. They do not include confidence intervals and should not be
interpreted as a general performance comparison between PPO and SAC.

| Run   | Observed behavior | Exploratory outcome |
|-------|-------------------|---------------------|
| SAC 1 | Lifting           | Did not learn placement |
| SAC 2 | Lift and place    | Placement emerged after roughly 800k steps |
| SAC 3 | Lift and place    | Placement emerged earlier, but remained seed-sensitive |
| PPO 1 | Grasping          | Repeatedly pushed the can into the table |
| PPO 2 | Lifting           | Stable partial behavior, no placement |

The original robosuite study also reports that SAC makes only slow progress in
long-horizon tasks such as PickPlace:

> “The SAC algorithm is able to solve three of the nine environments, including
> Block Lifting, Door Opening, and Two Arm Peg-in-Hole, while making slow
> progress in the other environments, which requires intelligent exploration
> in longer task horizons.”

Yu et al., 2020,
[“robosuite: A Modular Simulation Framework and Benchmark for Robot Learning”](https://arxiv.org/abs/2009.12293)

The results in this repository show that SAC can occasionally reach placement
under the simplified state and action representation. A systematic multi-seed
evaluation is required before drawing broader conclusions.

## Wrapper stack

### `RobosuiteGymnasiumAdapter`

Converts the robosuite API into a Gymnasium environment, selects state keys,
flattens observations, and exposes task success in the episode information.

### `RelativePositionWrapper`

Adds task-relevant geometric features to the observation:

- end-effector-to-object vector and distance;
- object-to-target-bin vector and distance.

These are observation features for the actor and critic; they do not add a new
reward term. The target-bin position is read from simulator state, so the setup
is state-based and uses privileged geometric information unavailable to a
vision-only real-world agent.

### `ActionTo4DoFWrapper`

Maps translation plus a gripper command to robosuite's 7-dimensional action.
End-effector rotation is fixed to a top-down orientation, which reduces the
exploration problem but also limits the range of possible grasps.

## Installation

Python 3.11 is recommended.

### Conda

```bash
git clone https://github.com/AT-Haas/RoboButler.git
cd RoboButler
conda env create -f environment.yml -n robo_butler
conda activate robo_butler
```

### `venv` and pip

Windows:

```powershell
py -3.11 -m venv venv
.\venv\Scripts\activate
pip install -r requirements.txt
```

Linux/macOS:

```bash
python3.11 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

On some Windows installations, robosuite may fail to locate `mujoco.dll`. If
that happens, copy
`<environment>/Lib/site-packages/mujoco/bin/mujoco.dll` to
`<environment>/Lib/site-packages/robosuite/utils/`.

## Training

Train one reproducible SAC run with seed 0:

```bash
python train.py --model-type SAC --start-seed 0
```

Train the same configuration with five consecutive seeds:

```bash
python train.py --model-type SAC --start-seed 0 --num-seeds 5
```

Useful options include:

```text
--model-type {SAC,PPO}
--start-seed 0
--num-seeds 5
--total-timesteps 2000000
--num-envs 2
--checkpoint-freq 100000
--keep-checkpoints 2
--resume
--use-single-object / --no-use-single-object
--output-dir out/runs
```

Each seed is stored separately:

```text
out/runs/sac_seed_0/
├── config.json
├── model.zip
├── vec_normalize.pkl
├── training_state.json
├── checkpoints/
│   └── <run-id>/
│       └── step_000001000000/
│           ├── model.zip
│           ├── vec_normalize.pkl
│           ├── replay_buffer.pkl
│           └── state.json
├── monitor/
└── tensorboard/
```

By default, a complete resumable checkpoint is saved every 100,000 environment
steps and the two newest checkpoints are retained. SAC checkpoints include the
replay buffer as well as the policy and normalization statistics. Pressing
`Ctrl+C` also writes a resumable checkpoint before exiting; after a crash, the
newest periodic checkpoint remains available.

Continue interrupted runs for seeds 0, 1, and 2:

```bash
python train.py \
  --model-type SAC \
  --start-seed 0 \
  --num-seeds 3 \
  --total-timesteps 1000000 \
  --resume
```

`--total-timesteps` is the target total per seed, not the number of additional
steps after resuming. The algorithm, environment count, seed, and object setup
must match the original run. With the default one-million-transition replay
buffer, one SAC checkpoint is approximately 150 MB in this setup, so retaining
two requires roughly 300 MB. Runs created before checkpoint support do not
contain a saved SAC replay buffer and therefore cannot be resumed safely.

The seed controls Python, NumPy, PyTorch, Stable-Baselines3, and the individual
environment processes. Exact bitwise reproducibility can still depend on the
MuJoCo, PyTorch, operating-system, and hardware versions.

## Quantitative evaluation

The default command evaluates the included best exploratory SAC checkpoint for
100 episodes with a separate evaluation seed:

```bash
python evaluate.py --num-episodes 100 --seed 10000
```

It reports and saves:

- task success count and success rate;
- mean and standard deviation of unnormalized episode returns;
- per-episode returns and success flags.

Metrics are written to `out/evaluation_metrics.json`. To evaluate a newly
trained seed:

```bash
python evaluate.py \
  --model-path out/runs/sac_seed_0/model.zip \
  --normalization-path out/runs/sac_seed_0/vec_normalize.pkl \
  --num-episodes 100 \
  --seed 10000
```

Generate a GIF of the first episode:

```bash
python evaluate.py --generate-gif --num-episodes 1
```

Open the interactive viewer:

```bash
python evaluate.py --render --num-episodes 5
```

## Waypoint demonstrations

`generate_waypoint_demos.py` provides a reproducible geometric teacher for the
single-can task. It uses the same observation features, 4-dimensional actions,
Panda OSC controller, and default 200-step time limit as SAC. It moves above the
can, descends, closes the gripper, checks finger contact, lifts, transports,
lowers, opens, retreats, and checks stable task success. A missed grasp can be
retried once; lost grasps and blocked waypoints are reported as failures.

Generate 10 attempted episodes with consecutive, explicitly reset seeds:

```bash
python generate_waypoint_demos.py --num-episodes 10 --start-seed 100000 --output-dir out/waypoint_demos
```

Only successful episodes are saved by default. The manifest includes every
attempt, failure reasons, success rate, controller parameters, episode seeds,
package versions, and the Git commit/dirty state. The output directory must be
empty, so existing datasets are never silently replaced. Use `--save-failures`
for debugging and `--debug` to log each waypoint transition. To watch a single
episode interactively, use a new output directory:

```bash
python generate_waypoint_demos.py --num-episodes 1 --start-seed 100000 --render --output-dir out/waypoint_preview
```

After checking the noiseless teacher, generate more varied demonstrations:

```bash
python generate_waypoint_demos.py --num-episodes 100 --start-seed 101000 --action-noise-std 0.01 --output-dir out/waypoint_demos_noisy
```

`--num-episodes` counts attempts, not guaranteed successes. Translation noise is
sampled from a dedicated RNG per episode; start-state randomization supplies
additional variation. `--max-episode-steps` can be increased for diagnostics,
but doing so changes the horizon compared with the SAC baseline. The generator
configures a writable Numba cache under `out/numba_cache` before loading
robosuite; an explicitly set `NUMBA_CACHE_DIR` takes precedence.

Each `.npz` can be loaded without pickle:

```python
import json
import numpy as np

with np.load("out/waypoint_demos/episode_0000_seed_100000.npz", allow_pickle=False) as demo:
    obs = {key[4:]: demo[key] for key in demo.files if key.startswith("obs/")}
    actions = demo["actions"]
    metadata = json.loads(demo["metadata_json"].item())
    # Transition t: obs[key][t], actions[t], obs[key][t + 1]
```

There are T actions/rewards and T+1 observations. Arrays `terminated` and
`truncated` retain the actual Gymnasium flags; stopping the teacher after a
successful placement does not invent an environment terminal. Per-step
`grasped`, `success`, and `phases` arrays aid debugging. Observations and rewards
are unnormalized; later SAC replay-buffer loading or actor imitation must
handle normalization explicitly.

This teacher uses privileged simulator geometry and finger contact. It is a
scripted baseline and demonstration source, not a learned policy or a
vision-based robot controller. Success requires release, retreat, and at least
five final success checks without finger grasp. Its rollouts end after that
confirmation, so episode returns cannot be compared directly to SAC rollouts
that always run for 200 steps. No simulator state is teleported or reward
function changed.

Local validation of the scripted teacher (robosuite 1.5.1 / MuJoCo 3.3.7):

| Episode seeds | Action noise std | Stable placements | Episode lengths |
|---------------|------------------|-------------------|-----------------|
| 0-19 | 0 | 20/20 | 148-183 steps |
| 100100-100119 | 0.01 | 20/20 | 137-183 steps |

Seeds 0 and 1 were also repeated in a fresh process, with exactly identical
saved observations, actions, rewards, and phase arrays on this machine. These
are validation results for a privileged scripted teacher, not SAC learning
results or a guarantee for every initialization. Local manifests and demos
are under `out/waypoint_validation_v2/` and `out/waypoint_validation_noisy/`;
generated data is excluded from Git. The second range was checked after
adjusting movement speed and waypoint timeouts using the first range.

## Tests

The lightweight wrapper tests do not start MuJoCo:

```bash
pytest -q
```

## Repository structure

```text
├── train.py                    # Multi-seed PPO/SAC training
├── evaluate.py                 # Quantitative evaluation and visualization
├── gymnasium_wrapper.py        # Observation, API, and action wrappers
├── panda_env_builder.py        # robosuite environment construction
├── training_checkpoint.py      # Atomic checkpoints and resume discovery
├── waypoint_controller.py      # Feedback-based geometric demonstrator
├── generate_waypoint_demos.py   # Seeded rollouts and numeric NPZ recording
├── gif_recorder_callback.py    # Evaluation GIF recording
├── plot_learning_curve.py      # Exploratory learning-curve plotting
├── tests/                      # Lightweight wrapper tests
├── phase1_artifacts/
│   ├── media/                  # Representative GIF and learning curves
│   └── models/                 # Selected checkpoints and normalization data
├── environment.yml
├── requirements.txt
└── LICENSE
```

## Limitations and focused next steps

Current limitations include state-only observations, privileged target
geometry, fixed end-effector orientation, shaped rewards, and limited
multi-seed evidence for the stored Phase-1 runs.

The most useful next steps are:

1. run identical configurations over at least three to five seeds and report
   success-rate confidence intervals;
2. compare the engineered state representation against an ablation without
   relative features;
3. investigate goal-conditioned learning or offline imitation data before
   increasing observation complexity with vision.

## License

This project is licensed under the MIT License.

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
python -m robobutler.experiments.train --model-type SAC --start-seed 0
```

Train the same configuration with five consecutive seeds:

```bash
python -m robobutler.experiments.train --model-type SAC --start-seed 0 --num-seeds 5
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
python -m robobutler.experiments.train \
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
python -m robobutler.evaluation.evaluate --num-episodes 100 --seed 10000
```

It reports and saves:

- task success count and success rate;
- mean and standard deviation of unnormalized episode returns;
- per-episode returns and success flags.

Metrics are written to `out/evaluation_metrics.json`. To evaluate a newly
trained seed:

```bash
python -m robobutler.evaluation.evaluate \
  --model-path out/runs/sac_seed_0/model.zip \
  --normalization-path out/runs/sac_seed_0/vec_normalize.pkl \
  --num-episodes 100 \
  --seed 10000
```

Generate a GIF of the first episode:

```bash
python -m robobutler.evaluation.evaluate --generate-gif --num-episodes 1
```

Open the interactive viewer:

```bash
python -m robobutler.evaluation.evaluate --render --num-episodes 5
```

## Waypoint demonstrations

`robobutler/demos/generate_waypoint_demos.py` provides a reproducible geometric teacher for the
single-can task. It uses the same observation features, 4-dimensional actions,
Panda OSC controller, and default 200-step time limit as SAC. It moves above the
can, descends, closes the gripper, checks finger contact, lifts, transports,
lowers, opens, retreats, and checks stable task success. A missed grasp can be
retried once; lost grasps and blocked waypoints are reported as failures.

Generate 10 attempted episodes with consecutive, explicitly reset seeds:

```bash
python -m robobutler.demos.generate_waypoint_demos --num-episodes 10 --start-seed 100000 --output-dir out/waypoint_demos
```

Only successful episodes are saved by default. The manifest includes every
attempt, failure reasons, success rate, controller parameters, episode seeds,
package versions, and the Git commit/dirty state. The output directory must be
empty, so existing datasets are never silently replaced. Use `--save-failures`
for debugging and `--debug` to log each waypoint transition. To watch a single
episode interactively, use a new output directory:

```bash
python -m robobutler.demos.generate_waypoint_demos --num-episodes 1 --start-seed 100000 --render --output-dir out/waypoint_preview
```

After checking the noiseless teacher, generate more varied demonstrations:

```bash
python -m robobutler.demos.generate_waypoint_demos --num-episodes 100 --start-seed 101000 --action-noise-std 0.01 --output-dir out/waypoint_demos_noisy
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

## Behavior cloning and SAC fine-tuning

Run the complete workflow from the project directory, in the `robo_butler`
conda environment:

```powershell
python -m robobutler.experiments.run_bc_sac --num-demos 100 --bc-epochs 200 --num-seeds 1 --total-timesteps 100000 --output-dir out/bc_sac
```

The stages are:

1. Record seeded waypoint demonstrations with small translation noise.
2. Train the **actual SAC actor** with supervised learning. Translation uses
   mean squared error; opening/closing uses binary cross entropy. The Gaussian
   exploration head starts with a small standard deviation of 0.03.
3. Evaluate the BC actor in MuJoCo on new start seeds. The pipeline stops before
   SAC if fewer than 50% of episodes produce a stable released placement.
4. Fine-tune with SAC, check the transition after 1,000 online steps, then
   evaluate every 20,000 steps, and evaluate both
   the best and final checkpoints on another held-out seed range.

Train/validation splitting keeps entire demonstrations together (80/20).
Observation statistics are fitted **only on training episodes**, then frozen
for BC, replay sampling, online SAC, and evaluation. Rewards stay in the
original task scale for this workflow. Vanilla `robobutler/experiments/train.py` runs without the BC
options retain their previous normalization and algorithm settings.

The demo buffer is separate from the online ring buffer. Each SAC batch uses
50% demos and 50% online transitions by default, so new experience cannot
overwrite or gradually dilute the demos. Raw observations/rewards are stored
and normalized only when sampled. Actual termination/truncation flags are
preserved; an early teacher stop after success is not a fake terminal.

The actor is warmstarted; the critic is new. Before interacting with the
environment, 500 critic-only updates are performed without changing the actor.
There is no 10,000-step random-action warmup. During fine-tuning, a
BC term in the joint actor loss anchors the policy to demonstrations; its weight decreases
linearly to zero over 100,000 online steps (`--bc-anchor-steps`), independently
of the requested run length. Its initial weight is 10 (`--bc-weight`). The
actor learning rate is 3e-5, ten times smaller than the critic's 3e-4, to avoid
quickly discarding the warmstart (`--actor-lr-scale 0.1`). This is a SAC+BC
experiment, not a full RLPD implementation. A fixed entropy
coefficient of 0.01 is used throughout this experiment instead of vanilla
SAC's automatic coefficient. These choices are configurable, not guarantees of
improvement over BC.

### Ablate the direct BC loss during SAC

Reuse the original BC model and its demos to compare the reference anchor
(`10`), a weaker anchor (`3`), and no anchor (`0`) in one command:

```powershell
python -m robobutler.experiments.run_bc_sac --demo-dir out/bc_sac/demos --bc-dir out/bc_sac/bc --bc-weights 10 3 0 --start-seed 0 --num-seeds 1 --total-timesteps 100000 --compare-checkpoint-step 80000 --held-out-eval-episodes 50 --final-eval-seed 800000 --record-plot-data --output-dir out/bc_anchor_ablation
```

Each variant starts from the **same BC actor and normalization**. The critic
warm-up and persistent demo replay remain unchanged, including at weight `0`.
Only the initial weight of the direct imitation loss changes; positive
weights follow the same linear decay schedule. This is **not** vanilla SAC
from scratch. With no `--bc-dir` the pipeline trains one shared BC actor
before running the sweep.

Variants train sequentially, with the same list of SAC training seeds in each.
With the command above, the pipeline runs three 100,000-step trainings and
then evaluates BC once and every variant's 80k and final policies on the same
50 test starts, with separate deferred validation for the learning curves.
The BC gate still runs before training. In sweep mode,
`--eval-freq` sets the checkpoint interval; the usual in-training placement
checks are skipped so they don't need an extra MuJoCo environment while SAC
is running. `--num-seeds 3` would run **nine** trainings; start with
one seed as a pilot. Use a different output directory for different settings,
or rerun the same command with `--resume` to continue an interrupted sweep.
The results are in `pipeline_results.json`; each variant's checkpoints,
TensorBoard logs, and evaluation files live under `variants/bc_weight_*/sac/`.

TensorBoard records `train/sac_actor_loss` and `train/weighted_bc_actor_loss`
separately. The sampled `train/sac_actor_grad_norm` and
`train/weighted_bc_actor_grad_norm` compare the sizes of the two contributions
with respect to the actor parameters **before** Adam. The scalar losses do
not measure optimizer influence; the gradients can also point in different
directions. These diagnostics do not add an optimizer step.

The initial BC policy participates in best-checkpoint selection. Selection
first maximizes stable-placement success rate, then mean raw episode return
when success rates tie. Exact ties retain the earlier checkpoint. Fine-tuning
can make a policy worse; a "best" checkpoint can therefore still be the BC
warmstart rather than an improved SAC policy. Evaluation files record the
actual online training step and gradient-update count, so this is visible.
The final checkpoint is retained separately.
The gradient-update field is SAC's internal counter; it does not count the
earlier supervised BC epochs or critic-only warmup.

The 100,000 online steps are **per seed**; critic/BC gradient updates do not
count towards that budget. Start with one seed to check the learning behavior.
Use `--num-seeds 3` and a new output directory for a later three-seed comparison.
All seeds share the same BC checkpoint and demonstration dataset, while SAC
initialization, replay sampling, and online environment streams are seeded
separately.

Artifacts are organized as follows:

```text
out/bc_sac/
  pipeline_config.json
  pipeline_results.json                 # final BC/SAC evaluation summary
  demos/                               # NPZ episodes and teacher manifest
  bc/
    model.zip
    vec_normalize.pkl
    bc_metrics.json                    # episode split, loss curves, data hash
  bc_evaluation.json
  sac/sac_seed_0/
    model.zip                          # final policy
    vec_normalize.pkl
    best/                              # best stable-placement evaluation
    checkpoints/                       # resumable model + replay + statistics
    tensorboard/
    evaluation_*.json
    best_held_out_evaluation.json
    final_held_out_evaluation.json
```

Success in this workflow means task success **without finger grasp for at
least five final environment steps**, not merely a high shaped reward or a
transient success flag. Evaluation contact checks are not policy inputs.
The earlier `robobutler/evaluation/evaluate.py` reports whether task success was seen anywhere in
an episode, so its success metric is not identical.

After a SAC interruption, repeat the **same command and options** with
`--resume` appended. Completed recording/BC/evaluation stages are reused and
SAC loads its latest full checkpoint. A non-empty output directory otherwise
causes an error rather than overwriting a run. The dataset and BC files must
remain available; their hashes are checked when resuming. A partially recorded
dataset is not appended automatically, and interrupted BC restarts rather
than restoring an optimizer mid-epoch.

To reuse an already completed dataset and skip recording:

```powershell
python -m robobutler.experiments.run_bc_sac --demo-dir out/waypoint_validation_noisy --bc-epochs 200 --num-seeds 1 --total-timesteps 100000 --output-dir out/bc_sac_existing_demos
```

Watch the best policy after training:

```powershell
python -m robobutler.evaluation.evaluate --model-path out/bc_sac/sac/sac_seed_0/best/model.zip --normalization-path out/bc_sac/sac/sac_seed_0/best/vec_normalize.pkl --render --num-episodes 3
```

BC can also be trained independently with `robobutler/experiments/train_bc.py`. The modules
`robobutler/demos/demo_dataset.py`, `robobutler/training/demonstration_sac.py`, and `robobutler/evaluation/policy_evaluation.py` keep data
loading, RL-specific changes, and evaluation separate so each part can be
tested without hiding the training logic in one large script.

### Compare saved BC and SAC checkpoints without retraining

For a completed pipeline with the 80,000-step checkpoint still available:

```powershell
python -m robobutler.experiments.compare_bc_sac --pipeline-dir out/bc_sac --output-dir out/bc_sac/comparison_v2 --num-episodes 50 --seed 600000
```

This evaluates BC, SAC at 80,000 steps, and final SAC on the original ten
validation starts (300000-300009), selects with the rule above, and **then**
evaluates all three on the same 50 new starts (600000-600049). The test results
do not decide which checkpoint is selected. Change `--checkpoint-step` if
another retained intermediate checkpoint is needed. This only selects among
these three saved policies, not every historical training checkpoint.

The original pipeline results and `best/` are preserved. The comparison writes:

```text
out/bc_sac/comparison_v2/
  comparison_config.json             # seeds, evaluator and source-file hashes
  comparison_results.json            # validation, test and paired comparisons
  execution_settings.json            # process/thread scheduling
  selected/
    model.zip                        # validation-selected policy, copied here
    vec_normalize.pkl
    selection.json                   # rule, candidates, scores, training step
    evaluation.json
  bc/                                # same layout for sac_80000 and sac_final
    validation.json
    test.json
    validation.log
    test.log
    validation_traces/               # numeric NPZ, one file per episode
    test_traces/
```

Use the same command with `--resume` after interruption. Matching completed
evaluations are reused; changed source files, evaluator code, seeds or episode
counts require a new output directory. One simulator runs at a time by default
to keep memory usage manageable. `--workers 3` is optional on machines with
enough RAM, and this scheduling option can be changed when resuming.

Rollouts still last 200 steps. The reported placement time is the start of the
**final uninterrupted** success-without-grasp streak, in simulated seconds
(20 control steps/second), and is averaged only over successful episodes.
Transient placements do not count as final success. Failure summaries use
grasp, lift (5 cm above the initial height after contact), transport, release,
placement, retreat/settling, or loss of an earlier stable placement. These are
geometric milestone diagnostics, not proof of a policy's internal failure
cause. Per-step traces store post-action object/end-effector positions,
actions, rewards and contact/success flags without pickle.

Wilson 95% intervals describe uncertainty over evaluation starts for each
fixed actor. Paired comparisons use identical seeds, and timing differences
use only starts where both policies succeeded. Neither 50 evaluation starts
nor these intervals replace multiple independent **training** seeds.

To inspect the newly selected actor:

```powershell
python -m robobutler.evaluation.evaluate --model-path out/bc_sac/comparison_v2/selected/model.zip --normalization-path out/bc_sac/comparison_v2/selected/vec_normalize.pkl --render --num-episodes 3
```

Local implementation validation (not a multi-seed learning benchmark):

- BC trained on 20 noisy teacher episodes placed successfully on 5/5 new
  start seeds (300000-300004). Whole episodes were split 16/4 for fitting and
  supervised validation.
- Repeating BC on the same second dataset and training seed produced exactly
  identical recorded loss histories on this machine.
- The complete pipeline was exercised with 20 newly recorded demonstrations.
  The final joint-loss smoke test used 500 critic-only updates, two environments,
  and 128 online steps. Both the retained best and final models placed on 2/2
  additional start seeds (500000-500001).
- Earlier alternating-update prototypes degraded the warmstart; those local
  artifacts are retained separately under `out/bc_sac_smoke_v1/` and `v2/`.
  The final implementation uses one combined SAC+BC actor update, a stronger
  anchor, and a smaller actor learning rate. The short successful check does
  **not** establish that longer SAC fine-tuning improves BC.

The final smoke-test manifest is `out/bc_sac_smoke_v3/pipeline_results.json`.
Generated data, models and development test results remain excluded from Git.

### Generate figures for reporting

Start with the held-out checkpoint comparison and the per-seed validation
curves. The comparison shows stable placement, placement time among successful
episodes, and raw return separately. Its Wilson intervals apply to each fixed
policy's test starts, not to training-seed variability. Each trained seed
gets its own row and learning curve; the shared BC baseline is not counted
as a new training seed.

```powershell
python scripts/plot_bc_sac_results.py --results out/bc_sac/comparison_100val_200test/comparison_results.json --trace-seed 700040
python scripts/plot_bc_sac_training.py --pipeline-dir out/bc_sac --gradient-norms
```

The first command writes `checkpoint_outcomes.png`, `failure_phases.png`,
and an optional matched-rollout figure for the requested start seed. It also
accepts a sweep's `pipeline_results.json`. Failure phases are heuristic; the
matched trace shows can height and gripper distance on the same start rather
than inferring motion from reward alone. `--training-seed` narrows either
script to one SAC seed when the figures would otherwise be crowded.

The second command uses `evaluation_*.json` for validation placement rate and
return by training step. `--gradient-norms` adds a separate diagnostic from
TensorBoard when both SAC and weighted BC gradient samples were saved. Older
and very short runs may not have those samples. Gradient norms do not show
whether the two gradients point in the same direction.

For a new experiment, append `--record-plot-data` to the `run_bc_sac` command
to save held-out rollout traces, including a matched BC baseline. In a sweep,
this also retains intermediate model/normalization pairs at the checkpoint
interval, without replay buffers. The pipeline evaluates those snapshots and
the final policies on the shared **validation** starts after training, before
running the **held-out** comparison. This adds evaluation episodes but does
not run a second simulator alongside training. Ordinary non-sweep runs already
produce validation curves; the flag adds the held-out traces and BC test.
Resume an opted-in run with the same flag. Missing snapshots from old sweeps
cannot be recreated from a final policy.

Both scripts write to a `figures/` directory next to their input by default.
Pass `--output-dir` to put drafts elsewhere; generated figures are not
automatically added to the README.

## Repository structure

```text
robobutler/
  env/           Panda environment and Gymnasium wrappers
  demos/         Waypoint teacher, recording, and dataset loading
  training/      Demonstration SAC, seeding, and checkpoints
  evaluation/    Policy evaluation, placement metrics, and rendering
  experiments/   Training and pipeline entry points
scripts/         Plotting and other standalone utilities
phase1_artifacts/  Published example models, plots, and GIFs
out/             Generated runs, demo recordings, and figures (ignored)
scratch/         Local prototypes (ignored)
```

Run the module commands in this README from the repository root. The plotting
utility, `python scripts/plot_learning_curve.py`, reads the historical run data
and writes a figure to `out/figures/`. Curated examples stay in
`phase1_artifacts/`.

Archived checkpoints can depend on the module layout that created them. If an
old checkpoint fails to load, use that revision or restore its legacy
imports locally.

If you have the local test suite, run `python -m pytest -q` from the repository
root. These test files are not part of the public repository.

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

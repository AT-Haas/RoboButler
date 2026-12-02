# Implementation notes

Details that didn't fit into the [README](../README.md). All commands run from the
repository root.

## Code layout

```text
robobutler/env/          robosuite environment and Gymnasium wrappers
robobutler/demos/        scripted waypoint teacher, recording, dataset loading
robobutler/training/     demonstration SAC, seeding, resumable checkpoints
robobutler/evaluation/   placement evaluation, failure diagnostics, rendering
robobutler/experiments/  entry points: run_bc_sac, train, train_bc, compare_bc_sac
scripts/                 reports and plots
results/                 README figures and the result files they are drawn from
pretrained/              the three validation-selected BC + SAC policies
phase1_artifacts/        models and media from the exploratory runs
```

## Environment wrappers

`RobosuiteGymnasiumAdapter` turns robosuite into a Gymnasium environment, keeps the
end-effector position, finger joints and can position, flattens them, and reports task
success in `info`. `RelativePositionWrapper` adds the end-effector-to-can and
can-to-bin vectors and distances. The bin position comes from the simulator, so this is
privileged information. `ActionTo4DoFWrapper` maps translation plus a gripper command
to robosuite's 7-D action and keeps the gripper pointing down.

## Training from scratch (`train.py`)

```bash
python -m robobutler.experiments.train --model-type SAC --start-seed 0 --num-seeds 3 \
  --total-timesteps 400000 --keep-policy-snapshots --output-dir out/sac_scratch
```

Other options: `--model-type PPO`, `--num-envs` (default 2), `--checkpoint-freq`
(default 100k), `--keep-checkpoints` (default 2), `--resume`. Each seed gets its own
folder with `config.json`, the final `model.zip` and `vec_normalize.pkl`,
`checkpoints/` (model, normalization, replay buffer), `monitor/` and `tensorboard/`.
`--keep-policy-snapshots` also keeps model and normalization at every checkpoint
interval, without the replay buffer, so `scripts/report_scratch_sac.py` can evaluate
them later.

The seed controls Python, NumPy, PyTorch, SB3 and the environment workers
(seed × 10000 + rank). Bitwise reproducibility can still depend on library versions and
hardware.

A SAC checkpoint with the full 1M-transition buffer is about 150 MB. `Ctrl+C` and
crashes in the training loop both try to save a checkpoint before exiting. To continue,
repeat the command with `--resume`. `--total-timesteps` is the total per seed, not the
number of extra steps. A resumed run restores networks, optimizers, entropy
coefficient, replay buffer and normalization, but it re-applies the seeds, so the
environments replay their start-state sequence from the beginning and the episode that
was running is lost. It is a valid sample of the same procedure, just not identical to
an uninterrupted run. Of the published runs, only scratch seed 4 was resumed (at step
279,598).

## Demonstrations

```bash
python -m robobutler.demos.generate_waypoint_demos --num-episodes 100 --start-seed 101000 \
  --action-noise-std 0.01 --output-dir out/waypoint_demos
```

`--num-episodes` counts attempts. Only successful episodes are saved unless you pass
`--save-failures`. `--render` shows the episode and `--debug` logs every waypoint. The
manifest records all attempts, failure reasons, controller parameters, seeds, package
versions and the Git commit. The output folder has to be empty, so a dataset is never
overwritten.

Each episode is an `.npz` that loads without pickle:

```python
import json
import numpy as np

with np.load("out/waypoint_demos/episode_0000_seed_101000.npz", allow_pickle=False) as demo:
    obs = {key[4:]: demo[key] for key in demo.files if key.startswith("obs/")}
    actions = demo["actions"]                              # T actions, T + 1 observations
    metadata = json.loads(demo["metadata_json"].item())
```

`terminated` and `truncated` are the real Gymnasium flags. Stopping the teacher after a
success does not create a fake terminal. Observations and rewards are stored
unnormalized. The teacher counts a success only after release, retreat and five
success checks without finger contact, and its episodes end there, so their returns
can't be compared with 200-step policy rollouts.

Before using it for BC I checked the teacher on two seed ranges:

| Seeds | Action noise | Stable placements | Episode length |
|---|---|---|---|
| 0–19 | 0 | 20/20 | 148–183 steps |
| 100100–100119 | 0.01 | 20/20 | 137–183 steps |

## BC + SAC pipeline (`run_bc_sac.py`)

The pipeline records demonstrations, trains BC, checks that BC places the can in at
least half of 10 validation episodes, fine-tunes with SAC, and finally evaluates BC and
the best and final SAC policies on the held-out starts.

| Option | Default | Meaning |
|---|---|---|
| `--num-demos`, `--demo-seed` | 100, 101000 | demonstration attempts and their first start seed |
| `--demo-dir`, `--bc-dir` | | reuse a recorded dataset, and optionally its trained BC policy |
| `--bc-epochs`, `--bc-seed` | 200, 0 | BC stops early after 40 epochs without validation improvement |
| `--start-seed`, `--num-seeds` | 0, 1 | SAC seeds, all sharing the same demonstrations and BC policy |
| `--total-timesteps` | 100000 | online SAC steps per seed |
| `--eval-freq`, `--eval-episodes`, `--eval-seed` | 20000, 10, 300000 | validation used for checkpoint selection |
| `--final-eval-seed`, `--held-out-eval-episodes` | 500000, 10 | held-out test |
| `--bc-weight` | 10 | initial weight of the BC term in the actor loss |
| `--bc-anchor-steps` | 100000 | steps over which that weight decays linearly to 0 |
| `--bc-weights` | | train one variant per weight from the same BC policy |
| `--critic-warmup-steps` | 500 | critic-only updates before the first environment step |
| `--demo-ratio` | 0.5 | share of demonstrations in every SAC batch |
| `--actor-lr-scale` | 0.1 | actor learning rate relative to the critic's 3e-4 |
| `--entropy-coef` | 0.01 | fixed SAC entropy coefficient |
| `--min-bc-success` | 0.5 | stop before SAC if BC is below this |
| `--record-plot-data` | off | save held-out rollout traces |
| `--resume` | | continue an interrupted pipeline |

Observation statistics are fitted on the BC training episodes and stay frozen for BC,
replay, online SAC and evaluation. Rewards are not normalized. Demonstrations live in
their own buffer, so online data never overwrites them, and both are normalized only
when sampled.

The validation check runs at step 0 (BC), after 1k steps, and then every
`--eval-freq` steps. The best checkpoint has the highest success rate, then the higher
return. Exact ties keep the earlier one. BC is a candidate, so `best/` can be the BC
policy if fine-tuning never beats it. Evaluation files record the training step and
gradient-update count of every policy.

```text
out/bc_sac/
  pipeline_config.json, pipeline_results.json
  demos/                     episodes and teacher manifest
  bc/                        model.zip, vec_normalize.pkl, bc_metrics.json
  bc_evaluation.json, bc_held_out_evaluation.json
  sac/sac_seed_0/
    model.zip, vec_normalize.pkl         final policy
    best/                                validation-selected policy
    checkpoints/, tensorboard/
    evaluation_*.json                    validation over training
    best_held_out_evaluation.json, final_held_out_evaluation.json
```

A non-empty output folder is refused unless you pass `--resume` with the same options.
Finished stages are then reused (their hashes are checked) and SAC continues from its
latest checkpoint. With `--bc-weights 10 3 0`, the variants train one after another into
`variants/bc_weight_*/`. In this mode only checkpoints are saved during training and
evaluated afterwards. TensorBoard logs the SAC and BC parts of the actor loss and their
gradient norms separately (`train/sac_actor_*`, `train/weighted_bc_actor_*`).

BC can also be trained on its own with `robobutler/experiments/train_bc.py`.

## Comparing saved checkpoints (`compare_bc_sac.py`)

```bash
python -m robobutler.experiments.compare_bc_sac --pipeline-dir out/bc_sac \
  --output-dir out/bc_sac/comparison --num-episodes 50 --seed 600000
```

This picks one of BC, SAC at 80k (`--checkpoint-step`) and final SAC on the validation
starts, then evaluates all three on the same new starts, with paired comparisons. It
can be resumed, and `--workers` runs several simulators in parallel if there is enough
memory.

## Evaluation

`robobutler/evaluation/policy_evaluation.py` produces every number in the README.
Rollouts always last 200 steps. Success means the episode ends with at least five steps
of task success without finger contact. Time to placement is the start of that final
streak, averaged over successful episodes. Each file also has a Wilson 95 % interval
over the evaluation starts. Failed episodes get a heuristic label from the first
missed milestone (grasp, lift by 5 cm, transport, release, placement, retreat).
Per-step positions, actions, rewards and contact flags can be saved as `.npz`
(`--record-plot-data` in the pipeline, `--trace-dir` when called directly). A direct
call needs `--demo-dir` only to rebuild the observation spaces.

```bash
python -m robobutler.evaluation.policy_evaluation --model-path <model.zip> \
  --normalization-path <vec_normalize.pkl> --demo-dir <demos> --num-episodes 100 --seed 900000
```

`robobutler/evaluation/evaluate.py` is the quick viewer from the README. Without
arguments it runs the BC + SAC policy in `pretrained/bc_sac_seed3/` from the first
held-out start (seed 900000). Only the first episode starts from exactly that seed.
It counts an episode as a success if robosuite reports success at any step, so its
numbers are higher than the strict ones.

Saved pipeline models still contain their demonstration replay buffer settings, with
the absolute path of the demonstrations on the training machine. Both evaluators
therefore load SAC models with an empty default buffer, so the policies in
`pretrained/` also run without the demonstrations.

## Reports and figures

The README lists the commands. `plot_bc_sac_multiseed.py` combines the runs of one
configuration into `multiseed_results.json` plus learning-curve and held-out plots.
`--full-pipeline` is for independent demo → BC → SAC replicates. `report_scratch_sac.py`
first evaluates the saved scratch snapshots and then does the same. For the step-0 point
it rebuilds each run's untrained policy from the run's seed. SB3 seeds PyTorch right
before it creates the networks, so this gives the same weights the run started with.
That policy is saved once under `initial_policies/` in the report folder, evaluated on
the validation starts only, and never selected as the best checkpoint. For a single
comparison or pipeline, `plot_bc_sac_results.py` and `plot_bc_sac_training.py` plot
outcomes, failure phases, a matched rollout (`--trace-seed`), validation curves and
gradient norms.

`make_side_by_side_gif.py` combines three GIFs from `evaluate.py --generate-gif` into the
synchronized README GIF. Its frame numbers (the release steps and the end of the clip)
belong to held-out start 900052 and come from the held-out evaluations of that start.

`plot_readme_figures.py --runs-dir out` reads the README figures' inputs straight from
the run directories. Without it, the script uses the copies in `results/data/`:
`full_pipeline_results.json` and the two `anchor_*_results.json` from
`plot_bc_sac_multiseed.py`, `scratch_sac_results.json` from `report_scratch_sac.py`,
`learning_curves.json` from the `evaluation_*.json` files of the three full pipelines
and from `sac_scratch_report/validation/`, `bc_weight_ablation_curves.json` from the
`evaluation_*.json` files of the six ablation runs, and the two rollouts (start seed 900052) from `bc_held_out_traces/` and
`sac/sac_seed_3/best_held_out_traces/` of the first full pipeline.

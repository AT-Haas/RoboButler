# RoboButler: Pick-and-Place from Scripted Demonstrations and SAC Fine-Tuning

A simulated Franka Panda learns to pick up a can and place it in the correct bin
([robosuite](https://robosuite.ai/) `PickPlace`). A scripted waypoint teacher records
100 demonstrations, behavior cloning (BC) turns them into a policy, and Soft
Actor-Critic (SAC) fine-tunes that policy online. During fine-tuning, the
demonstrations stay in the replay data and a decaying BC loss keeps the actor close to
them. Every result comes from three independent training runs and is measured on start
states that were never used for training or model selection.

The project is about building and evaluating a complete robot-learning pipeline
carefully in simulation, not about proposing a new algorithm.

<p align="center"><img src="results/media/bc_sac_policy.gif" width="384" alt="Fine-tuned policy placing the can"></p>

## Key results

- **BC already solves the task in this setting.** Trained on 100 scripted
  demonstrations, BC places the can stably from **98.3 ± 2.1 %** of 100 unseen start
  states.
- **SAC fine-tuning makes the policy faster, not more successful.** The
  validation-selected fine-tuned policies keep the success rate (**98.7 ± 2.3 %**) and
  place the can after **5.3 s instead of 7.1 s**, using at most 100k online steps.
- **The BC loss during fine-tuning is essential.** Without it, all three runs lost the
  warm start within the first 1,000 online steps (0 % validation success). One run
  recovered fully and two only partially. Their final policies place the can in
  **64.7 ± 31.0 %** of held-out episodes, compared with **93.3 ± 6.1 %** with the BC
  loss.
- **SAC from scratch is slow and seed-dependent.** With the same observations and
  actions, it reaches 6.3 ± 11.0 % after 100k steps and **46.3 ± 44.6 % after 400k
  steps**. One of three runs never placed the can.
- **Late fine-tuning is fragile.** Validation success starts to drop after 60k steps,
  when the decaying BC weight has fallen below 4. The final 100k-step policies are
  worse (90.3 ± 4.9 %) than the validation-selected ones, so checkpoint selection
  matters.

## Task

| | |
|---|---|
| Environment | robosuite 1.5.1 `PickPlace` with a single object (the can), MuJoCo 3.3.7 |
| Robot and control | Franka Panda with an operational-space controller at 20 Hz, 200-step episodes (10 s) |
| Observation | end-effector position, finger joint positions, can position, plus the end-effector → can and can → target-bin vectors and distances |
| Action | 3-D end-effector translation and an open/close gripper command, with the gripper always pointing down |
| Reward | robosuite's shaped reward (`reward_shaping=True`) |
| Success | the episode ends with at least 5 consecutive steps of robosuite task success while the fingers no longer grasp the can |

The setup is state-based, so the can and bin positions come straight from the simulator.

## Method

```mermaid
flowchart LR
    T[Scripted waypoint teacher] -->|100 successful episodes| D[(Demonstrations)]
    D --> BC[Behavior cloning<br/>of the SAC actor]
    BC -->|actor and frozen<br/>observation statistics| F[SAC fine-tuning<br/>up to 100k online steps]
    D -->|half of every batch| F
    F --> S[Checkpoint selection<br/>on 10 validation starts]
    S --> E[Held-out evaluation<br/>on 100 unseen starts]
```

1. **Scripted teacher.** A waypoint controller moves above the can, descends, closes
   the gripper (one retry if the grasp misses), lifts, transports, lowers, releases and
   retreats. It reads simulator state and adds small Gaussian action noise
   (σ = 0.01). It succeeded in all 400 attempts across the four demonstration sets used
   here.
2. **Behavior cloning.** BC trains the SAC actor itself, with mean squared error for the
   translation and binary cross-entropy for the gripper command. It trains on 80 of
   the 100 demonstration episodes and stops early when the imitation loss on the other
   20 stops improving. Observations are normalized with statistics from the 80
   training episodes, and these stay fixed during SAC fine-tuning and evaluation, so
   the BC actor always sees its inputs on the same scale.
3. **SAC fine-tuning.** The actor starts from BC, while the critic is new and receives
   500 critic-only updates before any interaction. Every batch is half demonstrations and
   half online transitions, kept in separate buffers so that online data never
   overwrites the demonstrations. This is the symmetric sampling of RLPD
   ([Ball et al., 2023](https://arxiv.org/abs/2302.02948)). Unlike RLPD, the actor
   loss also contains a BC term whose weight decays linearly from 10 to 0 over 100k
   steps. The actor learning rate is 10× lower than the critic's (3e-5 vs 3e-4), and
   the entropy coefficient is fixed at 0.01.
4. **Checkpoint selection.** Every 20k steps the policy is evaluated on 10 fixed
   validation starts. The checkpoint with the highest success rate is kept (ties
   broken by return). The BC policy is itself a candidate.

**Baseline.** SAC from scratch uses the same observations and actions with standard
Stable-Baselines3 SAC settings (automatic entropy tuning, running observation and
reward normalization, 10k random-action steps before learning starts) and 400k online
steps per run.

## Results

### Main comparison

100 held-out start states (seeds 900000–900099), three training runs per row.

![Held-out comparison of BC, BC + SAC and SAC from scratch](results/figures/summary_held_out.png)

| Policy | Online steps | Stable placements | Time to placement |
|---|---|---|---|
| BC only | 0 | 98.3 ± 2.1 % | 7.13 ± 0.13 s |
| BC + SAC, validation-selected | 60k–100k | **98.7 ± 2.3 %** | 5.34 ± 0.72 s |
| BC + SAC, final | 100k | 90.3 ± 4.9 % | **4.91 ± 0.02 s** |
| SAC from scratch | 100k | 6.3 ± 11.0 % | 6.16 s (1 run) |
| SAC from scratch | 400k | 46.3 ± 44.6 % | 4.96 ± 1.09 s (2 runs) |

Time to placement is averaged over successful episodes only. The three BC and
BC + SAC runs are fully independent. Each recorded its own demonstrations, trained its
own BC policy and fine-tuned it with its own SAC seed (3, 4 or 5).

Over training, on the 10 validation starts. Step 0 is the BC policy for BC + SAC and
the untrained policy for SAC from scratch. After that, BC + SAC was evaluated every 20k
steps and SAC from scratch every 100k steps from saved snapshots. Bands show ± 1 SD
across the three runs.

![Validation placement rate and return of BC + SAC and SAC from scratch](results/figures/learning_curves.png)

Because BC is already at the ceiling, fine-tuning shows up in speed rather than in the
placement rate. The return keeps rising while the placement rate stays flat, and the
time to placement drops by 25 % (selected checkpoints) to 31 % (final checkpoints).
Most failures of the final checkpoints are missed grasps (20 of 29 failed episodes). When SAC from scratch succeeds it is fast as well, but
whether it succeeds at all depends strongly on the seed (89, 50 and 0 placements out
of 100). This agrees with the robosuite benchmark, where SAC from scratch made only
slow progress on the longer-horizon tasks
([Zhu et al., 2020](https://arxiv.org/abs/2009.12293)).

The three policies side by side and in sync, all on the same typical held-out start
(seed 900052). The scratch run is seed 5.

![BC, BC + SAC and SAC from scratch side by side](results/media/policies_side_by_side.gif)

On this start, the fine-tuned policy picks the can up earlier, lifts it higher and gets
it into the bin about two seconds before BC.

![BC and BC + SAC on the same start state](results/figures/matched_rollout.png)

### Ablation of the BC loss during fine-tuning

Both variants start from the same BC policy and differ only in the initial BC weight.
The critic warm-up and the 50 % demonstration replay are identical. SAC seeds 0–2,
final policies evaluated on 50 held-out starts (810000–810049).

| BC weight | Validation success after 1k steps | Final policy, held-out |
|---|---|---|
| 10 → 0 (default) | 100 % in all runs | **93.3 ± 6.1 %** |
| 0 | 0 % in all runs | 64.7 ± 31.0 % |

The curves show the same 10 validation starts as above, over the course of fine-tuning.

![Validation placement rate and return with and without the BC term](results/figures/bc_weight_ablation.png)

Without the BC term, the actor loses the demonstrated behavior almost immediately,
even though half of every batch still consists of demonstrations, probably because it
follows the gradients of a freshly initialized critic. This resembles the performance
drop at the start of online fine-tuning reported in offline-to-online RL
([Nakamoto et al., 2023](https://arxiv.org/abs/2303.05479)). Only one of the three
runs recovered completely by 100k steps.

## Evaluation protocol

- **Success.** Every episode runs for the full 200 steps (10 s). It counts as a success
  only if it ends with at least 5 consecutive steps of robosuite task success while the
  fingers no longer grasp the can.
- **Time to placement.** The start of that final success streak, in simulated seconds.
- **Separate start states.** Demonstrations, validation (300000–300009) and the
  held-out tests (900000–900099, ablation 810000–810049) use separate seed ranges.
  Checkpoints are selected on the validation starts only, so the held-out starts never
  influence the selection.
- **Deterministic policies.** Evaluation uses the mean action.
- **Uncertainty.** ± is the sample standard deviation across the three training runs.
  It describes run-to-run variability and is not a confidence interval.

## Reproduce

<details>
<summary>Install, watch a trained policy and rerun all experiments</summary>

All commands run from the repository root.

### Install

Requires Python 3.11.

```bash
git clone https://github.com/AT-Haas/RoboButler.git
cd RoboButler
python3.11 -m venv venv && source venv/bin/activate
pip install -r requirements.txt
```

On Windows, robosuite 1.5.1 sometimes can't find `mujoco.dll`. Copying it from
`site-packages/mujoco/` to `site-packages/robosuite/utils/` fixes that.

### Watch a trained policy

`pretrained/` contains the three validation-selected BC + SAC policies from the main
comparison (seeds 3, 4 and 5). No training is needed.

```bash
python -m robobutler.evaluation.evaluate \
  --model-path pretrained/bc_sac_seed3/model.zip \
  --normalization-path pretrained/bc_sac_seed3/vec_normalize.pkl \
  --render --num-episodes 3 --seed 900000
```

Replace `--render --num-episodes 3` with `--generate-gif --num-episodes 1` to write a
GIF to `out/media/`. This quick evaluator counts an episode as a success if robosuite
reports success at any step, which is more lenient than the metric used above.

### Run the experiments

The published results come from commit `fc909b6`, trained on CPU (PyTorch 2.9.1, two
environment processes). One BC + SAC pipeline took about 2 hours, and one 400k-step
SAC run from scratch about 4.5–5 hours. Every run directory records its configuration,
seeds, package versions, file hashes and Git commit.

```bash
# Main comparison: three independent demonstrations -> BC -> SAC pipelines
python -m robobutler.experiments.run_bc_sac --demo-seed 104000 --bc-seed 3 --start-seed 3 \
  --held-out-eval-episodes 100 --final-eval-seed 900000 --record-plot-data --output-dir out/full_pipeline_rep0
python -m robobutler.experiments.run_bc_sac --demo-seed 105000 --bc-seed 4 --start-seed 4 \
  --held-out-eval-episodes 100 --final-eval-seed 900000 --record-plot-data --output-dir out/full_pipeline_rep1
python -m robobutler.experiments.run_bc_sac --demo-seed 106000 --bc-seed 5 --start-seed 5 \
  --held-out-eval-episodes 100 --final-eval-seed 900000 --record-plot-data --output-dir out/full_pipeline_rep2

# Ablation: one shared BC policy, SAC seeds 0-2, BC weight 10 (default) vs 0
python -m robobutler.experiments.run_bc_sac --demo-seed 101000 --bc-seed 0 --start-seed 0 --num-seeds 3 \
  --held-out-eval-episodes 50 --final-eval-seed 810000 --record-plot-data --output-dir out/anchor_w10
python -m robobutler.experiments.run_bc_sac --demo-dir out/anchor_w10/demos --bc-dir out/anchor_w10/bc \
  --bc-weight 0 --start-seed 0 --num-seeds 3 \
  --held-out-eval-episodes 50 --final-eval-seed 810000 --record-plot-data --output-dir out/anchor_w0

# Baseline: SAC from scratch, 400k steps per seed
python -m robobutler.experiments.train --model-type SAC --start-seed 3 --num-seeds 3 \
  --total-timesteps 400000 --keep-policy-snapshots --output-dir out/sac_scratch
```

Everything else uses the defaults, which are 100 demonstrations, up to 200 BC epochs,
100k SAC steps and validation every 20k steps. For the published ablation, seed 0 and seeds 1–2 were
run as two invocations with the same seeds. To continue an interrupted run, repeat its
command with `--resume`. Scratch seed 4 was resumed this way at step 279,598 after
MuJoCo ran out of memory in a worker.

The pipelines evaluate BC and SAC on the held-out starts themselves, while the scratch
runs only save snapshots that `report_scratch_sac.py` evaluates afterwards. The
reports combine the three runs of each experiment, and the last command draws the
README figures from them.

```bash
python scripts/plot_bc_sac_multiseed.py --full-pipeline --seeds 3 4 5 \
  --pipeline-dirs out/full_pipeline_rep0 out/full_pipeline_rep1 out/full_pipeline_rep2 \
  --output-dir out/full_pipeline_report
python scripts/plot_bc_sac_multiseed.py --pipeline-dirs out/anchor_w10 --seeds 0 1 2 --output-dir out/anchor_w10_report
python scripts/plot_bc_sac_multiseed.py --pipeline-dirs out/anchor_w0 --seeds 0 1 2 --output-dir out/anchor_w0_report
python scripts/report_scratch_sac.py --runs-dir out/sac_scratch --seeds 3 4 5 \
  --compare-checkpoint-step 100000 --output-dir out/sac_scratch_report
python scripts/plot_readme_figures.py --runs-dir out --output-dir out/figures
```

Without `--runs-dir`, `plot_readme_figures.py` redraws the figures from the result
files in `results/data/`.

The side-by-side GIF records held-out start 900052 with the BC and BC + SAC policies of
the first pipeline and the final scratch policy of seed 5, then cuts and syncs the
three recordings.

```bash
python -m robobutler.evaluation.evaluate --model-path out/full_pipeline_rep0/bc/model.zip \
  --normalization-path out/full_pipeline_rep0/bc/vec_normalize.pkl --generate-gif --num-episodes 1 --seed 900052
mv out/media/pickplace_can_eval.gif out/media/bc.gif
python -m robobutler.evaluation.evaluate --model-path out/full_pipeline_rep0/sac/sac_seed_3/best/model.zip \
  --normalization-path out/full_pipeline_rep0/sac/sac_seed_3/best/vec_normalize.pkl --generate-gif --num-episodes 1 --seed 900052
mv out/media/pickplace_can_eval.gif out/media/bc_sac.gif
python -m robobutler.evaluation.evaluate --model-path out/sac_scratch/sac_seed_5/model.zip \
  --normalization-path out/sac_scratch/sac_seed_5/vec_normalize.pkl --generate-gif --num-episodes 1 --seed 900052
mv out/media/pickplace_can_eval.gif out/media/scratch_sac.gif
python scripts/make_side_by_side_gif.py --output out/figures/policies_side_by_side.gif
```

</details>

## Repository layout

```text
robobutler/
  env/            robosuite environment and Gymnasium wrappers
  demos/          scripted waypoint teacher, recording and dataset loading
  training/       demonstration SAC, seeding and resumable checkpoints
  evaluation/     stable-placement evaluation, diagnostics and rendering
  experiments/    entry points: run_bc_sac, train, train_bc, compare_bc_sac
scripts/          evaluation reports and plotting
results/          figures, GIFs and the result files used in this README
pretrained/       validation-selected BC + SAC policies (seeds 3-5)
docs/             implementation details and project history
phase1_artifacts/ models and media from the exploratory phase
out/              generated runs (ignored by Git)
```

## Limitations

- **Simulation with privileged state.** The policy sees the true can and bin
  positions. There is no vision, no sensor noise and no real robot. The scripted teacher
  also uses
  privileged geometry and contact information.
- **Simplified task.** One object type, a fixed top-down gripper orientation and 4-D
  actions make exploration much easier than in the full robosuite task.
- **Ceiling effect.** BC is already near 100 %, so this task cannot show whether
  fine-tuning improves success, only whether it improves speed.
- **Three runs per condition.** Standard deviations from three runs are rough
  estimates, and with only 10 validation starts checkpoint selection is noisy.
- **Different baseline settings.** SAC from scratch uses standard Stable-Baselines3
  settings rather than the fine-tuning configuration, and the ~16k teacher transitions
  per demonstration set are not counted in the BC + SAC online budget.
- **Narrow ablation.** The BC-weight ablation uses one shared BC policy and only the
  weights 10 and 0.

## Next steps

1. Test whether the late drop is caused by the fading BC loss, by keeping a small
   constant weight or decaying it over a longer horizon.
2. Measure data efficiency with 10, 25 and 100 demonstrations.
3. Move to settings where BC is not saturated (all four objects, free gripper
   orientation, image observations), so that fine-tuning can show gains in success.

## Project history

Before this pipeline, PPO and SAC were trained from scratch in several exploratory
configurations. Both learned grasping or lifting, but only two of seven SAC attempts
and none of the PPO runs reached placement. Those single, unreplicated runs are kept
in [docs/history.md](docs/history.md).

## Further documentation

- [docs/implementation.md](docs/implementation.md) covers the wrappers, training and
  pipeline options, checkpoints and resuming, the demonstration format, evaluation tools
  and plotting scripts.
- [docs/history.md](docs/history.md) describes the exploratory PPO and SAC runs.

## References

- Y. Zhu, J. Wong, A. Mandlekar, R. Martín-Martín et al. *robosuite: A Modular
  Simulation Framework and Benchmark for Robot Learning.* 2020.
  [arXiv:2009.12293](https://arxiv.org/abs/2009.12293)
- T. Haarnoja, A. Zhou, P. Abbeel, S. Levine. *Soft Actor-Critic: Off-Policy Maximum
  Entropy Deep Reinforcement Learning with a Stochastic Actor.* ICML 2018.
  [arXiv:1801.01290](https://arxiv.org/abs/1801.01290)
- A. Raffin, A. Hill, A. Gleave, A. Kanervisto, M. Ernestus, N. Dormann.
  *Stable-Baselines3: Reliable Reinforcement Learning Implementations.* JMLR 22(268),
  2021. [jmlr.org/papers/v22/20-1364](https://jmlr.org/papers/v22/20-1364.html)
- P. J. Ball, L. Smith, I. Kostrikov, S. Levine. *Efficient Online Reinforcement
  Learning with Offline Data.* ICML 2023. [arXiv:2302.02948](https://arxiv.org/abs/2302.02948)
- M. Nakamoto, Y. Zhai, A. Singh, M. S. Mark, Y. Ma, C. Finn, A. Kumar, S. Levine.
  *Cal-QL: Calibrated Offline RL Pre-Training for Efficient Online Fine-Tuning.*
  NeurIPS 2023. [arXiv:2303.05479](https://arxiv.org/abs/2303.05479)

## License

MIT License, see [LICENSE](LICENSE).

# Robosuite PickPlace --- SAC Reinforcement Learning Project

*A research-focused RL pipeline for robotic manipulation using the Panda
arm.*

------------------------------------------------------------------------

## Overview

This project implements a **clean, modular reinforcement learning
system** for the Robosuite **PickPlace** task using a Franka Emika Panda
robot.\
The goal of Phase 1 is to:

-   build a **stable training pipeline** using SAC\
-   design a **clean abstraction layer** between Robosuite and
    Gymnasium\
-   simplify the action space for early learning\
-   inspect observation structure\
-   validate task solvability with low-level state information\
-   prepare the foundation for future *vision-based* learning

This project is the first step toward more advanced research in robotic
manipulation, sim-to-real transfer, and vision-based RL.

------------------------------------------------------------------------

## 🚀 Features

### ✔️ Stable Training Pipeline (SAC + VecNormalize)

-   Soft Actor-Critic (SAC) from Stable-Baselines3\
-   Multi-environment parallelism (`SubprocVecEnv`)\
-   Observation normalization (`VecNormalize`)\
-   Custom logging + TensorBoard integration

### ✔️ Modular Environment Architecture

The training environment uses a **layered wrapper design**:

1.  **Adapter Layer** -- converts Robosuite → Gymnasium API\
2.  **Feature Layer** -- adds useful structured observations (e.g.,
    relative positions)\
3.  **Safety Layer (optional)** -- downward-motion penalty near the
    table\
4.  **Action Simplification Layer** -- converts 7-DoF controller → 4-DoF
    RL actions

This results in a clean, readable, research-ready environment stack.

### ✔️ Simplified Action Space (4-DoF)

The agent controls:

-   Δx\
-   Δy\
-   Δz\
-   gripper open/close

Rotational dimensions are fixed, reducing complexity and improving
sample efficiency.

### ✔️ Clean Observation Selection

Only the essential keys are exposed to the agent:

-   `robot0_eef_pos`\
-   `robot0_eef_vel`\
-   `robot0_gripper_qpos`\
-   `Can_pos`\
-   plus automatically computed: `relative_pos = Can_pos − eef_pos`

This avoids noisy, high-dimensional signals and improves learning
stability.

------------------------------------------------------------------------

## 📊 Training Results (Phase 1)

**Episode reward increases steadily** with training, demonstrating that:

-   the simplified 4-DoF control architecture is sufficient\
-   the observation shaping is effective\
-   SAC converges reliably for this task

The episode length remains constant (fixed horizon = 200), as expected.

Example reward curve:

    (ep_rew_mean): rises from ~0 → 120–150 over 800k steps

This validates the correctness of the environment and training setup.

------------------------------------------------------------------------

## 🧱 Project Structure

    .
    ├── train.py                     # Main training script (SAC + VecEnv)
    ├── gymnasium_wrapper.py         # Adapter + feature + safety + action wrappers
    ├── silence_robosuite_utils.py   # Utility to suppress Robosuite log spam
    ├── out/
    │   ├── training_logs_sac/       # Monitor logs for each env
    │   ├── sac_panda_tensorboard/   # TensorBoard logs
    │   ├── sac_panda_pick_place.zip # Saved SAC model
    │   └── vec_normalize.pkl        # Saved normalization statistics
    └── README.md

------------------------------------------------------------------------

## 📦 Dependencies

-   Python 3.10+
-   Robosuite
-   Gymnasium
-   Stable-Baselines3
-   NumPy
-   MuJoCo (Robosuite backend)

To install:

``` bash
pip install gymnasium stable-baselines3 robosuite numpy
```

------------------------------------------------------------------------

## 🏗️ How to Run

``` bash
python train.py
```

This will:

-   build 2 parallel environments\
-   normalize observations\
-   train SAC for 1,000,000 timesteps\
-   log TensorBoard metrics\
-   save the trained model + normalization stats

TensorBoard:

``` bash
tensorboard --logdir out/sac_panda_tensorboard
```

------------------------------------------------------------------------

## 🔬 Research Motivation

This project serves as the **first stage** of a larger research effort
in:

-   robust manipulation learning\
-   vision-based robotic RL\
-   representations for pixel-to-control policies\
-   learning object-centric features from raw images\
-   sim-to-real transfer\
-   data-efficient control of real robot systems

The next phases will extend this foundation with:

-   camera-based observations\
-   custom CNN encoders\
-   segmentation-based object localization\
-   auxiliary tasks for feature learning\
-   prediction of failure modes

The long-term goal is to explore **vision-based dexterous manipulation**
and representation learning --- topics aligned with current research in
robotics and deep reinforcement learning.

------------------------------------------------------------------------

## 📘 Next Steps (Phase 2)

1.  Add pixel-based observations\
2.  Benchmark pure vision SAC (expecting failure)\
3.  Improve representation learning via:
    -   segmentation masks\
    -   keypoint detectors\
    -   auxiliary coordinate prediction\
4.  Evaluate training curves and feature quality\
5.  Move toward sim-to-real generalization techniques

------------------------------------------------------------------------

## 👤 Author

A self-driven robotics & AI student working toward advanced research in:

-   robot learning\
-   reinforcement learning\
-   representation learning\
-   high-dimensional control

This project is part of a personal research initiative to build skills
for a future PhD and contribute to cutting-edge robotics research.

------------------------------------------------------------------------

## 📄 License

MIT License (optional)

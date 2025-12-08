# Robosuite PickPlace RL – Phase 1

This repository contains my first reinforcement learning experiments in **robotic manipulation** using **Robosuite** and **Stable-Baselines3**.  
The goal: Train a **Franka Panda** robot to **pick up a can** and **place it into the correct bin** using *model-free RL*.

---

## Task Overview

- Environment: `PickPlace` from Robosuite
- Robot: Franka Panda
- Observation: End-effector position, gripper state, object pose + engineered relative features
- Action space: 4-DoF (x, y, z + gripper) via action wrapper
- Vectorized training with `SubprocVecEnv` + `VecNormalize`

---

## Training Result

Even with **sparse placing rewards** in Robosuite, **both PPO and SAC** consistently learn the **lifting phase**.  
**Placing** remains the main challenge: agents often just lift the can without successful placement.

A working trajectory looks like this:

> Example:  
> `![panda_pickplace](phase1_atrifacts/media/pickplace_can_eval.gif)`

---

## Learning Curves

Here are some of my representative runs (TensorBoard export):

> Example:  
> `![learning_curves](phase1_atrifacts/media/learning_curves.png)`

The curves clearly show:

- PPO learns very fast at the beginning, but tends to **plateau** after learning to lift
- SAC learns slower, but learns to place **unstably and inconsistently**
- After carefully tuning entropy, batch sizes, and reward-related features, SAC **rarely** learns placement  
  → *2 out of 7 successful full-task runs so far*

| Algorithm | Behaviour     | Outcome                                                              |
|-----------|---------------|----------------------------------------------------------------------|
| SAC 1     | Only lifting  | Sparse placing reward -> not learned placing                         |
| SAC 2     | Lift + Place  | Successful learning (after ~800k steps -> pretty slow)               |
| SAC 3     | Lift + Place  | Successful learning and quite fast                                   |
| PPO 1     | Only grasping | Grasps can but then keeps pushing into the ground instead of lifting |
| PPO 2     | Only lifting  | Stable but weaker asymptotic performance                             |

---

## Key Insight

The **original Robosuite paper** reports that **SAC could not solve PickPlace** reliably:

> *“The SAC algorithm is able to solve three of the nine environments, including Block Lifting, Door Opening, and Two Arm Peg-inHole, while making slow progress in the other environments, which requires
intelligent exploration in longer task horizons.”*  
> From: *“Robosuite: A Modular Simulation Framework for Robot Learning”*  
> Yu et al., 2020 — https://arxiv.org/abs/2009.12293

So the difficulty I observe is **expected** and discovering a working solution through parameter tuning is some notable progress.

---
## Architecture & Wrapper Stack

The core contribution of this project is a clean, modular wrapper stack that transforms raw MuJoCo data into a learnable MDP.

### 1. Adapter Layer (RobosuiteGymnasiumAdapter)
Converts the proprietary Robosuite dictionary structure into a standard **Gymnasium API**.
- Filters observation keys to focus on proprioception and object states.
- Flattens complex nested arrays into standard `spaces.Box` and `spaces.Dict`.

### 2. Feature Engineering Layer (RelativePositionWrapper)
To mitigate the impact of the sparse placement reward and aid the Critic in value estimation, this layer computes explicit relational features:
- **Vector Differences:** `eef_to_object`, `object_to_bin`.
- **Scalar Distances:** Euclidean norms of the above vectors (crucial for dense reward signals).
- **Ground Truth Extraction:** Dynamically queries the MuJoCo physics engine to locate the target bin.

### 3. Action Space Simplification (ActionTo4DoFWrapper)
Reduces the dimensionality of the problem to accelerate convergence:
- **Input:** 7-DoF (x, y, z, roll, pitch, yaw, gripper).
- **Mapped To:** 4-DoF (x, y, z, gripper).
- **Logic:** Orientation is locked to a top-down grasp approach, reducing the search space for the policy significantly.

## Project structure

```yaml
├── train.py # Main training script (SAC/PPO + VecEnv)
├── gymnasium_wrapper.py # Adapter + feature + action wrappers
├── evaluate.py # Script to visualize learned policy
├── silence_robosuite_utils.py # Utility to suppress Robosuite log spam
├── plot_learning_curve.py # Plot the learning curve (avg. reward over steps) from exported Tensorboard csv files
├── out/
│ ├── training_logs/ # Monitor logs for each env
│ ├── panda_tensorboard/ # TensorBoard logs
│ ├── PPO_panda_pick_place.zip # Saved PPO model
│ ├── PPO_vec_normalize.pkl # Saved normalization statistics
│ ├── SAC_panda_pick_place.zip # Saved SAC model
│ └── SAC_vec_normalize.pkl # Saved normalization statistics
├── media/ # Contains some media (gifs, graphs, ...) for each phase
├── models/ # Contains some of the most important models and normalizations for each phase
└── README.md
```

## Installation

```bash
# Clone the repository
git clone [https://github.com/AT-Haas/RoboButler.git](https://github.com/AT-Haas/RoboButler.git)
cd RoboButler

# Create a virtual environment
python -m venv venv
source venv/bin/activate  # or venv\Scripts\activate on Windows

# Install dependencies
pip install -r requirements.txt
```

## Usage

### Training
The training script utilizes `SubprocVecEnv` for parallel data collection.

```bash
python train.py
```
*Configuration such as MAX_EPISODE_LENGTH, num_envs, and hyperparameters can be modified directly in train.py.*

### Evaluation
To visualize the trained agent and render the environment:

```bash
python evaluation.py
```
This loads the saved model and normalization statistics from the `out/` directory and runs a deterministic evaluation loop.

## Current Project Status — *Phase 1 Complete*

| Skill                              |      Status      |
|------------------------------------|:----------------:|
| RL pipeline working end-to-end     |        ✅         |
| Learned **grasping** reliably      |        ✅         |
| Learned **lifting** quite reliably |       (✅)        |
| Learned **placing** occasionally   | 🟡 inconsistent  |
| Only proprioception observations   | ⚠️ no vision yet |

---

## Phase 2 — Planned Extensions

These will move the project toward **research-relevant** robotics learning:

### Observation Space
- Add camera observations (RGB-D / wrist cam)
- Add touch / tactile sensor observations

### Model-Based RL
- Explore trajectory optimization + learned dynamics
- MBPO / MPC / diffusion policies

### Generalization
- Domain randomization (textures, lighting, object shapes)
- Multi-object: cereal, milk, bread → distractors
- Curriculum learning for robust placement
- BC for robust placement

### Skill Structure
- Staged policies (grasp → transport → place)
- Success-based reward shaping or hindsight relabeling
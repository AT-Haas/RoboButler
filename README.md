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

![panda_pickplace](phase1_artifacts/media/pickplace_can_eval.gif)

---

## Learning Curves

Here are some of my representative runs (TensorBoard export):

![learning_curves](phase1_artifacts/media/learning_curves.png)

The curves clearly show:

- PPO learns very fast at the beginning, but tends to **plateau** after learning to lift
- SAC learns slower, but learns to place **unstably and inconsistently**
- After carefully tuning entropy, batch sizes, and observation space, SAC **rarely** learns placement  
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
├── panda_env_builder.py # Contains class to create the panda robosuite environment
├── plot_learning_curve.py # Plot the learning curve (avg. reward over steps) from exported Tensorboard csv files
├── out/
│ ├── media/ # Contains some outputted media (gifs, graphs, ...)
│ ├── models/ # Contains outputted models and normalizations
│ │ ├── PPO_panda_pick_place.zip # Saved PPO model (default path)
│ │ ├── PPO_vec_normalize.pkl # Saved normalization statistics (default path)
│ │ ├── SAC_panda_pick_place.zip # Saved SAC model (default path)
│ │ └── SAC_vec_normalize.pkl # Saved normalization statistics (default path)
│ ├── training_logs/ # Monitor logs for each env
│ └── panda_tensorboard/ # TensorBoard logs
├── phase1_artifacts/
│ ├── media/ # Contains some meaningful media (gifs, graphs, ...) for phase 1
│ └── models/ # Contains some of the most important models and normalizations of phase 1
├── README.md
└── LICENSE
```

## Installation

### Using conda (recommended)

```bash
# 1. Clone the repository
git clone https://github.com/AT-Haas/RoboButler.git
cd RoboButler

# 2. Create the environment from environment.yml
# We use -n to force the name "robo_butler" regardless of what is in the yaml
conda env create -f environment.yml -n robo_butler

# 3. Activate the environment
conda activate robo_butler
```

### Using pip

Windows:
```bash
# 1. Clone the repository
git clone https://github.com/AT-Haas/RoboButler.git
cd RoboButler

# 2. Create the virtual environment using Python 3.11
# (Requires Python 3.11 to be installed and accessible)
py -3.11 -m venv venv

# 3. Activate the environment
.\venv\Scripts\activate

# 4. Install dependencies
pip install -r requirements.txt
```

Linux/Mac:
```bash
# 1. Clone the repository
git clone https://github.com/AT-Haas/RoboButler.git
cd RoboButler

# 2. Create the virtual environment using Python 3.11
# (Requires python3.11 to be installed on your system)
python3.11 -m venv venv

# 3. Activate the environment
source venv/bin/activate

# 4. Install dependencies
pip install -r requirements.txt
```

## Usage

Hint: On windows, the error `FileNotFoundError: Could not find module 'C:\Users\anton\miniconda3\envs\robo_butler\Lib\site-packages\robosuite\utils\mujoco.dll' (or one of its dependencies). Try using the full path with constructor syntax.` 
might be thrown when trying to execute one of the scripts. This can be fixed by copying 
`path-to-your-env\Lib\site-packages\mujoco\bin\mujoco.dll` to `path-to-your-env\Lib\site-packages\robosuite\utils\`.

### Training
The training script utilizes `SubprocVecEnv` for parallel data collection.

For using SAC:
```bash
python train.py
```

You can also specify the algorithm:
```bash
python train.py --model_type PPO
```

*Configuration such as MAX_EPISODE_LENGTH, num_envs, and hyperparameters can be modified directly in train.py.*

### Evaluation
To visualize the trained agent and render the environment:

```bash
python evaluate.py
```
This loads the saved model and normalization statistics from the `./out/models/` directory (default SAC) and runs a deterministic evaluation loop.

You can also specify a model and normalization path as well as generate a GIF instead of having a live viewer, e.g. like this to see the best SAC run so far:
```bash
python evaluate.py --model_path ./phase1_artifacts/models/SAC_3_placing_fast_learning/SAC_3_model.zip  --normalization_path ./phase1_artifacts/models/SAC_3_placing_fast_learning/SAC_3_normalization.pkl  --generate_gif True
```

## Current Project Status — *Phase 1 Complete*

| Skill                                   |      Status      |
|-----------------------------------------|:----------------:|
| RL pipeline working end-to-end          |        ✅         |
| Learned **grasping** reliably           |        ✅         |
| Learned **lifting** reliably (only SAC) |       (✅)        |
| Learned **placing** occasionally        | 🟡 inconsistent  |
| Only proprioception observations        | ⚠️ no vision yet |

---

## Phase 2 — Planned Extensions

These will move the project from a simple test project to an actually **research-relevant** robotics learning:

### Model-Based RL
- Explore trajectory optimization + learned dynamics
- MBPO / MPC / PETS

### Generalization
- BC for robust placement
- Domain randomization (textures, lighting, object shapes)
- Multi-object: cereal, milk, bread → distractors

### Observation Space
- Add camera observations (RGB-D / wrist cam)
- Add touch / tactile sensor observations

### Skill Structure
- Staged policies (grasp → transport → place)
- Success-based reward shaping or hindsight relabeling

### Quite advanced (ultimate goal)
- Advanced SOTA MBRL (like DreamerV3, Drama, ...)
- Meta RL (like VariBAD, Hypernetworks in RL, PACOH-RL, ...)
- VLAs (like RT-1, RT-2, OpenVLA, ThinkACt, ...)
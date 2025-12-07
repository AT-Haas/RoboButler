import os
from stable_baselines3 import SAC, PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from train import QuietResetWrapper

os.environ["MUJOCO_GL"] = "glfw"

import robosuite as suite
from robosuite import load_composite_controller_config
from gymnasium.wrappers import TimeLimit

from gymnasium_wrapper import (
    RobosuiteGymnasiumAdapter,
    RelativePositionWrapper,
    ActionTo4DoFWrapper
)

MAX_EPISODE_LENGTH = 200


def make_eval_env(single_object_mode=True):
    """
    Creates evaluation environment with SAME wrapper stack as training.

    Args:
        single_object_mode: True = only can, False = all objects
    """
    controller_config = load_composite_controller_config(
        controller="BASIC",
        robot="Panda"
    )

    env_raw = suite.make(
        env_name="PickPlace",
        robots="Panda",
        has_renderer=True,  # Render ON for visualization
        has_offscreen_renderer=False,
        use_camera_obs=False,
        control_freq=20,
        horizon=MAX_EPISODE_LENGTH + 1,
        ignore_done=False,  # Allow success state
        reward_shaping=True,
        controller_configs=controller_config,
        object_type="can",
        single_object_mode=2 if single_object_mode else 0,  # Match training
    )

    # 1. API Adapter + Key Selection
    env = RobosuiteGymnasiumAdapter(
        env_raw,
        keys=[
            'robot0_eef_pos',
            'robot0_gripper_qpos',
            'Can_pos',
        ]
    )

    env = QuietResetWrapper(env)

    # 2. Feature Engineering
    env = RelativePositionWrapper(env)

    # 3. 4-DoF conversion (must match training!)
    env = ActionTo4DoFWrapper(env)

    # 4. Time limit
    env = TimeLimit(env, max_episode_steps=MAX_EPISODE_LENGTH)

    return env


def main():
    print("=== Model Evaluation for Robosuite PickPlace ===\n")

    single_object_mode = True  # Set to match your training config
    model_type = "PPO"

    model_path = f"out/{model_type}_panda_pick_place"
    norm_path = f"out/{model_type}_vec_normalize.pkl"

    print(f"Configuration:")
    print(f"  Model: {model_path}")
    print(f"  Normalization: {norm_path}")
    print(f"  Single object: {single_object_mode}\n")

    # Create vectorized environment
    env = DummyVecEnv([lambda: make_eval_env(single_object_mode)])

    # Load normalization statistics (CRITICAL!)
    if os.path.exists(norm_path):
        print("Loading normalization statistics...")
        env = VecNormalize.load(norm_path, env)
        env.training = False  # Disable updates during evaluation
        env.norm_reward = True  # Match training
        print("✓ Normalization loaded\n")
    else:
        print("WARNING: No normalization stats found!")
        print("Agent will see unnormalized observations and likely fail.\n")

    # Load trained model
    if not os.path.exists(model_path + ".zip"):
        print(f"ERROR: Model not found at {model_path}.zip")
        print("Train a model first using train.py")
        return

    print(f"Loading model from {model_path}...")
    if model_type == "SAC":
        model = SAC.load(model_path)
    elif model_type == "PPO":
        model = PPO.load(model_path)
    else:
        model = None
        print(f"Unknown model type: {model_type}")
    print("Model loaded\n")


    print("Starting evaluation...")
    print("Press Ctrl+C to stop\n")
    print("-" * 50)

    obs = env.reset()
    episode_num = 1
    total_reward = 0
    step_count = 0

    try:
        while True:
            # Get action from model
            # deterministic=True for evaluation (no exploration noise)
            action, _ = model.predict(obs, deterministic=False)

            # Execute action
            obs, reward, done, info = env.step(action)
            total_reward += reward[0]
            step_count += 1

            # Render (this will be visible if has_renderer=True)
            env.render()

            # Check if episode finished
            if done[0]:
                print(f"Episode {episode_num} finished:")
                print(f"  Steps: {step_count}")
                print(f"  Total reward: {total_reward:.2f}")

                # Check for success in info dict
                if 'success' in info[0]:
                    success = info[0]['success']
                    print(f"  Success: {success}")

                print("-" * 50)

                # Reset for next episode
                episode_num += 1
                total_reward = 0
                step_count = 0
                # Note: VecEnv automatically resets, obs is already the new reset state

    except KeyboardInterrupt:
        print("\nEvaluation stopped by user.")
    finally:
        env.close()
        print("Environment closed.")


if __name__ == "__main__":
    main()
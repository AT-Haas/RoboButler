import os

# Set environment variable (Best practice, though seemingly ignored)
os.environ["MUJOCO_GL"] = "glfw"

from stable_baselines3 import SAC, PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
import robosuite as suite
from robosuite import load_composite_controller_config

# Monkey patch robosuite since MUJOCO_GL not set correctly
try:
    from robosuite.utils import binding_utils

    # print(f"DEBUG: Overwriting binding_utils._MUJOCO_GL (was {getattr(binding_utils, '_MUJOCO_GL', 'unknown')}) to 'glfw'")
    binding_utils._MUJOCO_GL = "glfw"
except ImportError:
    pass

from train import QuietResetWrapper
from gymnasium.wrappers import TimeLimit
from gymnasium_wrapper import (
    RobosuiteGymnasiumAdapter,
    RelativePositionWrapper,
    ActionTo4DoFWrapper
)
from GifRecorderCallback import GifRecorderCallback

MAX_EPISODE_LENGTH = 200


def make_eval_env(single_object_mode=True, generate_gif=False):
    controller_config = load_composite_controller_config(
        controller="BASIC",
        robot="Panda"
    )

    env_raw = suite.make(
        env_name="PickPlace",
        robots="Panda",
        has_renderer=not generate_gif,
        has_offscreen_renderer=generate_gif,
        use_camera_obs=False,
        control_freq=20,
        horizon=MAX_EPISODE_LENGTH + 1,
        ignore_done=False,
        reward_shaping=True,
        controller_configs=controller_config,
        object_type="can",
        single_object_mode=2 if single_object_mode else 0,
    )

    env = RobosuiteGymnasiumAdapter(
        env_raw,
        keys=['robot0_eef_pos', 'robot0_gripper_qpos', 'Can_pos']
    )

    env = QuietResetWrapper(env)
    env = RelativePositionWrapper(env)
    env = ActionTo4DoFWrapper(env)
    env = TimeLimit(env, max_episode_steps=MAX_EPISODE_LENGTH)

    return env


def main():
    print("=== Model Evaluation ===\n")

    SINGLE_OBJECT_MODE = True
    GENERATE_GIF = True
    MODEL_TYPE = "SAC"

    model_path = f"out/{MODEL_TYPE}_panda_pick_place"
    norm_path = f"out/{MODEL_TYPE}_vec_normalize.pkl"

    print(f"Configuration:")
    print(f"  Mode: {'GIF Generation' if GENERATE_GIF else 'Live Viewer'}")
    print(f"  Model: {model_path}")

    env = DummyVecEnv([lambda: make_eval_env(SINGLE_OBJECT_MODE, generate_gif=GENERATE_GIF)])

    if os.path.exists(norm_path):
        print("Loading normalization statistics...")
        env = VecNormalize.load(norm_path, env)
        env.training = False
        env.norm_reward = True
        print("Normalization loaded\n")
    else:
        print("WARNING: No normalization stats found!")

    if not os.path.exists(model_path + ".zip"):
        print(f"ERROR: Model not found at {model_path}.zip")
        return

    print(f"Loading model...")
    if MODEL_TYPE == "SAC":
        model = SAC.load(model_path)
    elif MODEL_TYPE == "PPO":
        model = PPO.load(model_path)
    else:
        print(f"ERROR: Model type {MODEL_TYPE} not supported")
    print("Model loaded\n")

    gif_callback = None
    if GENERATE_GIF:
        gif_callback = GifRecorderCallback()
        gif_callback.eval_env = env
        # --- FIX: Manually attach the model to the callback ---
        gif_callback.model = model
        # ----------------------------------------------------

    print("Starting evaluation...")
    print("Press Ctrl+C to stop\n")
    print("-" * 50)

    obs = env.reset()
    episode_num = 1
    total_reward = 0
    step_count = 0

    try:
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, done, info = env.step(action)
            total_reward += reward[0]
            step_count += 1

            if GENERATE_GIF:
                # Calls BaseCallback.on_step() -> _on_step()
                gif_callback.on_step()
            else:
                env.render()

            if done[0]:
                print(f"Episode {episode_num} finished:")
                print(f"  Steps: {step_count}")
                print(f"  Total reward: {total_reward:.2f}")

                if 'success' in info[0]:
                    success = info[0]['success']
                    print(f"  Success: {success}")

                if GENERATE_GIF:
                    gif_callback.save_gif(filename_prefix="pickplace_can_eval")

                print("-" * 50)

                episode_num += 1
                total_reward = 0
                step_count = 0

                if GENERATE_GIF and episode_num > 1:
                    print("GIF limit reached (1 episode). Exiting.")
                    break

    except KeyboardInterrupt:
        print("\nEvaluation stopped by user.")
        if GENERATE_GIF:
            gif_callback.save_gif(filename_prefix="interrupted_run")
        env.close()


if __name__ == "__main__":
    main()

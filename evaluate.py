import os
os.environ["MUJOCO_GL"] = "glfw"  # Set environment variable (seemingly ignored)

from stable_baselines3 import SAC, PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

# Monkey patch robosuite since MUJOCO_GL not set correctly
try:
    from robosuite.utils import binding_utils
    # print(f"DEBUG: Overwriting binding_utils._MUJOCO_GL (was {getattr(binding_utils, '_MUJOCO_GL', 'unknown')}) to 'glfw'")
    binding_utils._MUJOCO_GL = "glfw"
except ImportError:
    pass

from GifRecorderCallback import GifRecorderCallback
from panda_env_builder import PandaEnvBuilder



def main():
    print("=== Model Evaluation ===\n")

    SINGLE_OBJECT_MODE = True
    GENERATE_GIF = False
    MODEL_TYPE = "PPO"

    model_path = f"./out/models/{MODEL_TYPE}_panda_pick_place"
    norm_path = f"./out/models/{MODEL_TYPE}_vec_normalize.pkl"

    print(f"Configuration:")
    print(f"  Mode: {'GIF Generation' if GENERATE_GIF else 'Live Viewer'}")
    print(f"  Model: {model_path}")

    env_builder = PandaEnvBuilder(
        rank=0,
        log_dir=None,
        use_single_object=SINGLE_OBJECT_MODE,
        is_training_env=False,
        generate_gif=GENERATE_GIF
    )

    env = DummyVecEnv([env_builder])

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
        gif_callback.model = model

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

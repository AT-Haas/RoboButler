"""Closed-loop placement checks for BC and demonstration-assisted SAC."""

import argparse
from contextlib import redirect_stderr
from io import StringIO
import json
import logging
import os
from pathlib import Path

from robobutler._paths import PROJECT_ROOT

os.environ.setdefault("NUMBA_CACHE_DIR", str(PROJECT_ROOT / "out/numba_cache"))
with redirect_stderr(StringIO()):
    try:
        __import__("gym")
    except ImportError:
        pass

import numpy as np
from stable_baselines3.common.callbacks import BaseCallback


def evaluate_placements(model, normalizer, num_episodes, start_seed, metrics_path):
    from robobutler.env.panda_env_builder import PandaEnvBuilder

    # robosuite reset(seed) uses global NumPy. Evaluation must not change the
    # random stream that samples the training replay buffer afterwards.
    numpy_state = np.random.get_state()
    env = None
    episodes = []
    try:
        env = PandaEnvBuilder(
            rank=1,
            log_dir=None,
            use_single_object=True,
            is_training_env=False,
        )()
        raw = env
        while hasattr(raw, "env"):
            raw = raw.env
        can = raw.objects[raw.object_to_id["can"]]

        for index in range(num_episodes):
            seed = start_seed + index
            observation, _ = env.reset(seed=seed)
            episode_return = 0.0
            stable_steps = 0
            ever_grasped = False
            for step in range(200):
                normalized = normalizer.normalize_obs(observation)
                action, _ = model.predict(normalized, deterministic=True)
                observation, reward, terminated, truncated, info = env.step(action)
                episode_return += float(reward)
                grasped = bool(raw._check_grasp(
                    gripper=raw.robots[0].gripper,
                    object_geoms=can.contact_geoms,
                ))
                ever_grasped = ever_grasped or grasped
                if info.get("success", False) and not grasped:
                    stable_steps += 1
                else:
                    stable_steps = 0
                if terminated or truncated:
                    break
            result = {
                "seed": seed,
                "return": episode_return,
                "steps": step + 1,
                "ever_grasped": ever_grasped,
                "success": stable_steps >= 5,
            }
            episodes.append(result)
            logging.info("Evaluation seed=%d success=%s grasped=%s return=%.2f",
                         seed, result["success"], ever_grasped, episode_return)
    finally:
        if env is not None:
            env.close()
        np.random.set_state(numpy_state)

    summary = {
        "num_episodes": num_episodes,
        "start_seed": start_seed,
        "deterministic": True,
        "success_definition": "task success without finger grasp for at least 5 final steps",
        "success_count": sum(episode["success"] for episode in episodes),
        "success_rate": float(np.mean([episode["success"] for episode in episodes])),
        "mean_return": float(np.mean([episode["return"] for episode in episodes])),
        "episodes": episodes,
    }
    destination = Path(metrics_path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


class PlacementEvaluationCallback(BaseCallback):
    def __init__(self, output_dir, frequency, num_episodes, start_seed):
        super().__init__()
        self.output_dir = Path(output_dir)
        self.frequency = frequency
        self.num_episodes = num_episodes
        self.start_seed = start_seed
        self.next_evaluation = None
        self.best_rate = -1.0
        previous = self.output_dir / "best" / "evaluation.json"
        if previous.is_file():
            self.best_rate = json.loads(previous.read_text(encoding="utf-8"))["success_rate"]

    def _evaluate(self):
        summary = evaluate_placements(
            self.model,
            self.model.get_vec_normalize_env(),
            self.num_episodes,
            self.start_seed,
            self.output_dir / f"evaluation_{self.num_timesteps:012d}.json",
        )
        self.logger.record("eval/stable_success_rate", summary["success_rate"])
        self.logger.record("eval/mean_return", summary["mean_return"])
        if summary["success_rate"] < self.best_rate:
            logging.warning(
                "Placement success dropped from the best %.0f%% to %.0f%%. "
                "The best checkpoint is retained separately.",
                100 * self.best_rate,
                100 * summary["success_rate"],
            )
        if summary["success_rate"] > self.best_rate:
            self.best_rate = summary["success_rate"]
            best = self.output_dir / "best"
            best.mkdir(parents=True, exist_ok=True)
            self.model.save(str(best / "model.zip"))
            self.model.get_vec_normalize_env().save(str(best / "vec_normalize.pkl"))
            (best / "evaluation.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

    def _on_training_start(self):
        self.next_evaluation = (self.num_timesteps // self.frequency + 1) * self.frequency
        if self.num_timesteps == 0:
            self._evaluate()
            # Check the transition to RL early, before spending a whole
            # 20,000-step interval on a policy that might have regressed.
            self.next_evaluation = min(self.frequency, 1_000)

    def _on_step(self):
        if self.num_timesteps >= self.next_evaluation:
            self._evaluate()
            self.next_evaluation = (self.num_timesteps // self.frequency + 1) * self.frequency
        return True


def main():
    from stable_baselines3 import SAC
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    from robobutler.demos.demo_dataset import DemoSpaceEnv, load_demos

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-path", type=Path, required=True)
    parser.add_argument("--normalization-path", type=Path, required=True)
    parser.add_argument("--demo-dir", type=Path, required=True,
                        help="Used only to construct matching spaces, not for evaluation rollouts.")
    parser.add_argument("--num-episodes", type=int, default=10)
    parser.add_argument("--seed", type=int, default=300_000)
    parser.add_argument("--metrics-path", type=Path, default=Path("out/placement_evaluation.json"))
    args = parser.parse_args()
    if args.num_episodes < 1 or args.seed < 0:
        parser.error("Episode count must be positive and seed non-negative.")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    dataset = load_demos(args.demo_dir)
    space_env = DummyVecEnv([lambda: DemoSpaceEnv(dataset.observations)])
    normalizer = VecNormalize.load(str(args.normalization_path), space_env)
    model = SAC.load(str(args.model_path), device="cpu")
    try:
        summary = evaluate_placements(
            model, normalizer, args.num_episodes, args.seed, args.metrics_path
        )
        logging.info("Stable placement success: %d/%d", summary["success_count"], args.num_episodes)
    finally:
        normalizer.close()


if __name__ == "__main__":
    main()

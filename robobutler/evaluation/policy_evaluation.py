"""Closed-loop placement checks for BC and demonstration-assisted SAC."""

import argparse
from collections import Counter
from contextlib import redirect_stderr
import hashlib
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

from robobutler.evaluation.placement_diagnostics import PlacementDiagnostics


SELECTION_RULE = "highest success rate, then highest mean raw return; exact ties retain earlier policy"


def selection_score(summary):
    return (summary["success_rate"], summary["mean_return"])


def file_sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def policy_source(model_path, normalization_path):
    return {
        "model_path": str(Path(model_path).resolve()),
        "model_sha256": file_sha256(model_path),
        "normalization_path": str(Path(normalization_path).resolve()),
        "normalization_sha256": file_sha256(normalization_path),
    }


def success_interval(successes, count):
    """Wilson 95% interval for evaluation starts, not training-seed variance."""
    z = 1.959963984540054
    rate = successes / count
    denominator = 1 + z * z / count
    center = (rate + z * z / (2 * count)) / denominator
    half_width = z * np.sqrt(rate * (1 - rate) / count + z * z / (4 * count * count)) / denominator
    return [max(0.0, float(center - half_width)), min(1.0, float(center + half_width))]


def evaluate_placements(model, normalizer, num_episodes, start_seed, metrics_path,
                        source=None, trace_dir=None):
    from robobutler.env.panda_env_builder import PandaEnvBuilder

    if num_episodes < 1 or start_seed < 0:
        raise ValueError("Episode count must be positive and seed non-negative.")
    if normalizer.training or normalizer.norm_reward:
        raise ValueError("Placement evaluation requires frozen observation statistics and raw rewards.")
    trace_directory = Path(trace_dir) if trace_dir is not None else None
    if trace_directory is not None:
        trace_directory.mkdir(parents=True, exist_ok=True)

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
            diagnostics = PlacementDiagnostics(raw, observation)
            trace = []
            for step in range(200):
                normalized = normalizer.normalize_obs(observation)
                action, _ = model.predict(normalized, deterministic=True)
                observation, reward, terminated, truncated, info = env.step(action)
                episode_return += float(reward)
                grasped = bool(raw._check_grasp(
                    gripper=raw.robots[0].gripper,
                    object_geoms=can.contact_geoms,
                ))
                task_success = bool(info.get("success", False))
                diagnostics.update(step + 1, observation, grasped, task_success)
                if trace_directory is not None:
                    trace.append((np.array(observation["Can_pos"], copy=True),
                                  np.array(observation["robot0_eef_pos"], copy=True),
                                  np.array(action, copy=True), float(reward), grasped, task_success))
                if terminated or truncated:
                    break
            result = {
                "seed": seed,
                "return": episode_return,
                "steps": step + 1,
                **diagnostics.result(step + 1),
            }
            if trace_directory is not None:
                trace_path = trace_directory / f"seed_{seed}.npz"
                np.savez_compressed(trace_path,
                                    can_position=np.asarray([row[0] for row in trace]),
                                    eef_position=np.asarray([row[1] for row in trace]),
                                    actions=np.asarray([row[2] for row in trace]),
                                    rewards=np.asarray([row[3] for row in trace]),
                                    grasped=np.asarray([row[4] for row in trace]),
                                    task_success=np.asarray([row[5] for row in trace]),
                                    control_freq_hz=np.asarray(diagnostics.control_freq))
                result["trace_path"] = str(trace_path.resolve())
            episodes.append(result)
            logging.info("Evaluation %d/%d seed=%d success=%s return=%.2f placement_step=%s failure=%s",
                         index + 1, num_episodes, seed, result["success"], episode_return,
                         result["final_stable_placement_step"], result["failure_phase"])
    finally:
        if env is not None:
            env.close()
        np.random.set_state(numpy_state)

    successes = sum(episode["success"] for episode in episodes)
    placement_times = [episode["placement_seconds"] for episode in episodes if episode["success"]]
    training_steps = getattr(model, "num_timesteps", None)
    updates = getattr(model, "_n_updates", None)
    summary = {
        "schema_version": 2,
        "policy": {
            "num_timesteps": int(training_steps) if training_steps is not None else None,
            "gradient_updates": int(updates) if updates is not None else None,
            "training_seed": int(model.seed) if getattr(model, "seed", None) is not None else None,
            "origin": "bc_warmstart" if training_steps == 0 else "sac_finetuned",
            "source": source,
        },
        "num_episodes": num_episodes,
        "start_seed": start_seed,
        "deterministic": True,
        "success_definition": "task success without finger grasp for at least 5 final steps",
        "success_count": successes,
        "success_rate": float(np.mean([episode["success"] for episode in episodes])),
        "mean_return": float(np.mean([episode["return"] for episode in episodes])),
        "success_rate_wilson_95": success_interval(successes, num_episodes),
        "mean_placement_seconds_successes_only": float(np.mean(placement_times)) if placement_times else None,
        "timing_definition": "start of the final uninterrupted success-without-grasp streak, simulation seconds",
        "failure_phase_definition": "heuristic unmet physical milestone, not an identified causal failure",
        "lift_threshold_m": 0.05,
        "failure_counts": dict(Counter(episode["failure_phase"] for episode in episodes if not episode["success"])),
        "trace_definition": "one post-action state per row; row 0 is environment step 1" if trace_directory else None,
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
        self.best_return = -float("inf")
        previous = self.output_dir / "best" / "evaluation.json"
        if previous.is_file():
            previous_summary = json.loads(previous.read_text(encoding="utf-8"))
            self.best_rate = previous_summary["success_rate"]
            self.best_return = previous_summary.get("mean_return", -float("inf"))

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
        if selection_score(summary) > (self.best_rate, self.best_return):
            self.best_rate = summary["success_rate"]
            self.best_return = summary["mean_return"]
            summary["selection_rule"] = SELECTION_RULE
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
    parser.add_argument("--trace-dir", type=Path, help="Optional numeric per-step traces for diagnosis.")
    parser.add_argument("--torch-threads", type=int, default=1)
    args = parser.parse_args()
    if args.num_episodes < 1 or args.seed < 0 or args.torch_threads < 1:
        parser.error("Episode count/threads must be positive and seed non-negative.")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    dataset = load_demos(args.demo_dir)
    import torch
    torch.set_num_threads(args.torch_threads)
    space_env = DummyVecEnv([lambda: DemoSpaceEnv(dataset.observations)])
    normalizer = VecNormalize.load(str(args.normalization_path), space_env)
    normalizer.training = False
    normalizer.norm_reward = False
    # The saved demonstration replay buffer points to the training machine's demos.
    # Evaluation needs no buffer, so SB3 builds its default one with a single slot.
    model = SAC.load(str(args.model_path), device="cpu", buffer_size=1,
                     custom_objects={"replay_buffer_class": None, "replay_buffer_kwargs": {}})
    try:
        summary = evaluate_placements(
            model, normalizer, args.num_episodes, args.seed, args.metrics_path,
            source=policy_source(args.model_path, args.normalization_path), trace_dir=args.trace_dir,
        )
        logging.info("Stable placement success: %d/%d", summary["success_count"], args.num_episodes)
    finally:
        normalizer.close()


if __name__ == "__main__":
    main()

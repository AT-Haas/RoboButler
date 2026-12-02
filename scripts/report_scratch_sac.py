"""Evaluate saved scratch-SAC policies and reuse the BC/SAC report plots.

Run this script with the reproduction checkout as the working directory.
It reads trained policies and normalization statistics; it never trains a model.
The untrained policy of each run is rebuilt from its seed and evaluated as the
step-0 point of the validation curve, so the curve starts where BC + SAC starts.
"""

import argparse
from copy import deepcopy
import json
import logging
from pathlib import Path
import sys

import plot_bc_sac_multiseed as plots
import plot_bc_sac_results as outcome_plots


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")


def check_report_directory(output, settings, run_ids):
    """Prevent cached curves from mixing training runs or evaluation starts."""
    path = output / "report_config.json"
    if path.is_file():
        previous = plots.read_json(path)
        if previous["settings"] != settings:
            raise ValueError("Use the same evaluation options or choose a new report output directory.")
        if any(run_ids.get(seed) != run_id for seed, run_id in previous["run_ids"].items()):
            raise ValueError("The output contains another training run or a larger seed set; use a new directory.")
    write_json(path, {"settings": settings, "run_ids": run_ids})


def saved_runs(root, seeds=None, checkpoint_steps=None):
    runs = {}
    reference = None
    for directory in sorted(root.glob("sac_seed_*")):
        config = plots.read_json(directory / "config.json")
        seed = config["seed"]
        if seeds is not None and seed not in seeds:
            continue
        state = plots.read_json(directory / "training_state.json")
        if config.get("warmstart") or config["model_type"] != "SAC":
            raise ValueError(f"Expected vanilla scratch SAC: {directory}")
        if state["status"] != "completed" or state["run_id"] != config["active_run_id"]:
            raise ValueError(f"Run is incomplete or its metadata disagree: {directory}")
        if state["num_timesteps"] != config["total_timesteps"] or not config["use_single_object"]:
            raise ValueError(f"Expected a completed single-can training budget: {directory}")
        common = {key: config[key] for key in (
            "model_type", "num_envs", "environment_seed_scheme", "use_single_object", "total_timesteps",
        )}
        if reference is not None and common != reference:
            raise ValueError("Scratch runs have different budgets or environment configurations.")
        reference = common
        policies = {}
        for folder in ("policy_snapshots", "checkpoints"):
            for policy in sorted((directory / folder / state["run_id"]).glob("step_*")):
                metadata = plots.read_json(policy / "state.json")
                expected = {"run_id": state["run_id"], "seed": seed, "model_type": "SAC",
                            "num_envs": config["num_envs"], "use_single_object": True}
                if not metadata.get("complete") or any(metadata.get(key) != value for key, value in expected.items()):
                    raise ValueError(f"Checkpoint belongs to another run or is incomplete: {policy}")
                step = metadata["num_timesteps"]
                if policy.name != f"step_{step:012d}" or not 0 < step <= state["num_timesteps"]:
                    raise ValueError(f"Invalid checkpoint step: {policy}")
                policies.setdefault(step, policy)
        # The final archive includes the last optimizer update. Prefer it to
        # a callback snapshot saved at the same environment step.
        policies[state["num_timesteps"]] = directory
        if checkpoint_steps is not None:
            missing = set(checkpoint_steps) - set(policies)
            if missing:
                raise ValueError(f"Requested snapshots are missing for seed {seed}: {sorted(missing)}")
            policies = {step: policy for step, policy in policies.items()
                        if step in checkpoint_steps or step == state["num_timesteps"]}
        for policy in policies.values():
            for filename in ("model.zip", "vec_normalize.pkl"):
                if not (policy / filename).is_file():
                    raise ValueError(f"Missing policy file: {policy / filename}")
        if seed in runs:
            raise ValueError(f"Duplicate training seed: {seed}")
        runs[seed] = {"directory": directory, "config": config, "state": state, "policies": policies}
    if not runs or (seeds is not None and set(runs) != set(seeds)):
        raise ValueError(f"Requested scratch seeds {seeds}; found {sorted(runs)} under {root}.")
    return runs, reference


class PolicyEvaluator:
    def __init__(self, project_root, torch_threads):
        # Import the evaluator from the checkout that produced the run. The
        # plotting script can live in the separate development checkout.
        sys.path.insert(0, str(project_root))
        import torch
        import robobutler.evaluation.policy_evaluation as evaluator

        torch.set_num_threads(torch_threads)
        self.evaluator = evaluator
        self.source_sha256 = plots.hash_file(evaluator.__file__)
        self.completed = {}

    def evaluate(self, policy, step, seed, episodes, start_seed, destination, trace_dir=None):
        from stable_baselines3 import SAC
        from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
        from robobutler.demos.demo_dataset import DemoSpaceEnv
        import numpy as np

        source = self.evaluator.policy_source(policy / "model.zip", policy / "vec_normalize.pkl")
        key = (source["model_sha256"], source["normalization_sha256"], episodes, start_seed, bool(trace_dir))
        summary = plots.read_json(destination) if destination.is_file() else None
        if summary is not None:
            valid = (summary.get("source_evaluator_sha256") == self.source_sha256
                     and summary.get("policy", {}).get("source") == source
                     and summary.get("num_episodes") == episodes and summary.get("start_seed") == start_seed
                     and summary.get("deterministic") is True)
            if valid and (trace_dir is None or all(Path(row.get("trace_path", "")).is_file()
                                                 for row in summary.get("episodes", []))):
                plots.check_episodes(summary)
                self.completed[key] = summary
                logging.info("Reusing %s", destination)
                return summary
        if key in self.completed:
            summary = deepcopy(self.completed[key])
            summary["policy"]["source"] = source
            write_json(destination, summary)
            return summary
        logging.info("Evaluating seed %d, step %d on %d starts from %d", seed, step, episodes, start_seed)
        # SAC.load otherwise recreates the million-transition training buffer.
        # This instance is used only for prediction, so reserve a tiny buffer.
        model = SAC.load(str(policy / "model.zip"), device="cpu", buffer_size=1)
        if int(model.num_timesteps) != step or model.seed != seed:
            raise ValueError(f"Model archive does not match its step/seed metadata: {policy}")
        # Construct only an observation-space holder from the saved policy.
        # No demonstration data or demonstration statistics enter this report.
        observations = {key: np.zeros((1, *space.shape), dtype=np.float32)
                        for key, space in model.observation_space.spaces.items()}
        space_env = DummyVecEnv([lambda: DemoSpaceEnv(observations)])
        normalizer = VecNormalize.load(str(policy / "vec_normalize.pkl"), space_env)
        normalizer.training = False
        normalizer.norm_reward = False
        try:
            summary = self.evaluator.evaluate_placements(
                model, normalizer, episodes, start_seed, destination,
                source=source, trace_dir=trace_dir,
            )
        finally:
            normalizer.close()
        summary["policy"]["origin"] = "scratch_sac"
        summary["source_evaluator_sha256"] = self.source_sha256
        write_json(destination, summary)
        self.completed[key] = summary
        return summary


def save_initial_policy(run, destination):
    """Save the untrained policy a scratch run started from.

    train.py creates the model with build_model(..., seed), and Stable-Baselines3
    seeds PyTorch with that seed right before it initializes the networks. The
    same seed, settings and library versions therefore give the same untrained
    actor. At step 0 the observation normalization has not seen any data yet.
    The policy is saved once and then reused, so its cached evaluation stays valid.
    """
    if all((destination / name).is_file() for name in ("model.zip", "vec_normalize.pkl")):
        return destination
    import torch
    from stable_baselines3.common.utils import set_random_seed
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    from robobutler.env.panda_env_builder import PandaEnvBuilder
    from robobutler.experiments.train import build_model
    from robobutler.training.seed_utils import environment_seed

    config = run["config"]
    seed = config["seed"]

    def build():
        # Same construction as a fresh train.py run, only without monitor logs.
        set_random_seed(seed)
        env = DummyVecEnv([
            PandaEnvBuilder(rank=rank, log_dir=None, use_single_object=config["use_single_object"],
                            is_training_env=True, seed=environment_seed(seed, rank))
            for rank in range(config["num_envs"])
        ])
        vec_env = VecNormalize(env, norm_obs=True, norm_reward=True, clip_obs=10.0)
        return build_model("SAC", vec_env, destination, seed), vec_env

    logging.info("Rebuilding the untrained policy of seed %d", seed)
    model, vec_env = build()
    check, check_env = build()
    check_env.close()
    pairs = zip(model.policy.state_dict().values(), check.policy.state_dict().values())
    if not all(torch.equal(a, b) for a, b in pairs):
        vec_env.close()
        raise ValueError(f"Building seed {seed} twice gave different networks; step 0 is not reproducible.")
    destination.mkdir(parents=True, exist_ok=True)
    model.save(destination / "model.zip")
    vec_env.save(destination / "vec_normalize.pkl")
    vec_env.close()
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--seeds", type=int, nargs="+")
    parser.add_argument("--checkpoint-steps", type=int, nargs="+", help="Limit validation to these saved steps plus the final policy.")
    parser.add_argument("--compare-checkpoint-step", type=int, help="Also test this fixed saved checkpoint, e.g. 100000.")
    parser.add_argument("--eval-episodes", type=int, default=10)
    parser.add_argument("--eval-seed", type=int, default=300000)
    parser.add_argument("--held-out-eval-episodes", type=int, default=100)
    parser.add_argument("--final-eval-seed", type=int, default=900000)
    parser.add_argument("--record-plot-data", action="store_true", help="Save held-out rollout traces.")
    parser.add_argument("--torch-threads", type=int, default=2)
    args = parser.parse_args()
    if min(args.eval_episodes, args.held_out_eval_episodes, args.torch_threads) < 1 or min(args.eval_seed, args.final_eval_seed) < 0:
        parser.error("Episode/thread counts must be positive and evaluation seeds non-negative.")
    if args.eval_seed < args.final_eval_seed + args.held_out_eval_episodes and args.final_eval_seed < args.eval_seed + args.eval_episodes:
        parser.error("Validation and held-out starts must not overlap.")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    root, output = args.runs_dir.resolve(), args.output_dir.resolve()
    try:
        runs, config = saved_runs(root, args.seeds, args.checkpoint_steps)
        project = next((parent for parent in root.parents if (parent / "robobutler").is_dir()), None)
        if project is None:
            raise ValueError("Place the runs under the RoboButler checkout that produced them.")
        if args.compare_checkpoint_step is not None and any(args.compare_checkpoint_step not in run["policies"] for run in runs.values()):
            raise ValueError("The fixed comparison checkpoint must be among each run's evaluated policies.")
        evaluator = PolicyEvaluator(project, args.torch_threads)
        settings = {"runs_dir": str(root), "eval_episodes": args.eval_episodes, "eval_seed": args.eval_seed,
                    "held_out_eval_episodes": args.held_out_eval_episodes, "final_eval_seed": args.final_eval_seed,
                    "checkpoint_steps": args.checkpoint_steps, "compare_checkpoint_step": args.compare_checkpoint_step,
                    "evaluator_sha256": evaluator.source_sha256}
        run_ids = {str(seed): run["state"]["run_id"] for seed, run in runs.items()}
        check_report_directory(output, settings, run_ids)
        initial_policies = {}
        for seed, run in sorted(runs.items()):
            initial_policies[seed] = save_initial_policy(run, output / "initial_policies" / f"sac_seed_{seed}")
            run["policies"][0] = initial_policies[seed]
        selections, plot_runs, evaluations = {}, {}, []
        for seed, run in sorted(runs.items()):
            directory = output / "validation" / f"sac_seed_{seed}"
            candidates = []
            for step, policy in sorted(run["policies"].items()):
                metrics = evaluator.evaluate(policy, step, seed, args.eval_episodes, args.eval_seed,
                                             directory / f"evaluation_{step:012d}.json")
                candidates.append((step, policy, metrics))
            # The untrained step-0 policy is only a curve point, not a candidate.
            trained = [row for row in candidates if row[0] > 0]
            selections[seed] = max(trained, key=lambda row: evaluator.evaluator.selection_score(row[2]))
            plot_runs[seed] = {"directory": directory, "checkpoints": {}}
        # Finish validation and checkpoint selection before examining test starts.
        for seed, run in sorted(runs.items()):
            step, policy, _ = selections[seed]
            policies = [("best", step, policy)]
            if args.compare_checkpoint_step is not None:
                step = args.compare_checkpoint_step
                policies.append((f"step_{step}", step, run["policies"][step]))
            policies.append(("final", run["state"]["num_timesteps"], run["directory"]))
            for name, step, policy in policies:
                directory = output / "held_out" / f"sac_seed_{seed}"
                trace_dir = directory / f"{name}_traces" if args.record_plot_data else None
                metrics = evaluator.evaluate(policy, step, seed, args.held_out_eval_episodes,
                                             args.final_eval_seed, directory / f"{name}.json", trace_dir)
                plot_runs[seed]["checkpoints"][name] = metrics
                evaluations.append({"training_seed": seed, "checkpoint": name, "metrics": metrics})
        points, curves, protocol = plots.learning_data(plot_runs)
        groups = plots.aggregate_outcomes(plot_runs)
        report = {"status": "completed", "kind": "scratch_sac", "runs_dir": str(root),
                  "training_seeds": sorted(runs), "training_config": config, "sample_sd_ddof": 1,
                  "selection_rule": evaluator.evaluator.SELECTION_RULE,
                  "validation_protocol": protocol, "learning_curves": curves, "held_out": groups,
                  "sac_evaluations": evaluations,
                  "initial_policies": {str(seed): {"directory": str(path),
                                                   "note": "untrained policy rebuilt from the training seed"}
                                       for seed, path in sorted(initial_policies.items())},
                  "source_runs": [{"directory": str(run["directory"]), "run_id": run["state"]["run_id"],
                                   "config_sha256": plots.hash_file(run["directory"] / "config.json")}
                                  for _, run in sorted(runs.items())]}
        write_json(output / "scratch_results.json", report)
        figures = output / "figures"
        figures.mkdir(parents=True, exist_ok=True)
        plots.plot_learning(points, curves, figures, scratch=True)
        plots.plot_outcomes(groups, None, figures, scratch=True)
        rows = outcome_plots.held_out_rows(report)
        outcome_plots.plot_outcomes(rows, figures)
        outcome_plots.plot_failures(rows, figures)
        print(output / "scratch_results.json")
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()

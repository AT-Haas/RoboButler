"""Supervised warmstart of the SAC actor from successful waypoint episodes."""

import argparse
from contextlib import redirect_stderr
from copy import deepcopy
import hashlib
from importlib.metadata import version
from io import StringIO
import json
import logging
import os
from pathlib import Path

from robobutler._paths import PROJECT_ROOT, source_file

os.environ.setdefault("NUMBA_CACHE_DIR", str(PROJECT_ROOT / "out/numba_cache"))
with redirect_stderr(StringIO()):
    try:
        __import__("gym")
    except ImportError:
        pass

import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.utils import set_random_seed
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from robobutler.demos.demo_dataset import DemoSpaceEnv, load_demos
from robobutler.training.demonstration_sac import imitation_loss


def fit_normalizer(dataset, train_indices):
    space_env = DummyVecEnv([lambda: DemoSpaceEnv(dataset.observations)])
    normalizer = VecNormalize(space_env, norm_obs=True, norm_reward=False, clip_obs=10.0)

    # Validation episodes must not influence the preprocessing statistics.
    for key, values in dataset.observations.items():
        normalizer.obs_rms[key].update(values[train_indices])

    # Keep this coordinate system fixed during BC, evaluation AND SAC.
    # Changing it later would change the inputs of an already trained actor.
    normalizer.training = False
    return normalizer


def tensor_observations(normalizer, observations, device):
    normalized = normalizer.normalize_obs(observations)
    tensors = {}
    for key, values in normalized.items():
        tensors[key] = torch.as_tensor(values, device=device)
    return tensors


def validation_loss(actor, observations, actions, indices, batch_size):
    total_loss = 0.0
    with torch.no_grad():
        for start in range(0, len(indices), batch_size):
            batch_indices = indices[start:start + batch_size]
            batch_observations = {}
            for key, values in observations.items():
                batch_observations[key] = values[batch_indices]
            loss = imitation_loss(actor, batch_observations, actions[batch_indices])
            total_loss += float(loss) * len(batch_indices)
    return total_loss / len(indices)


def train_bc(args):
    output = Path(args.output_dir)
    if output.exists() and any(output.iterdir()):
        raise ValueError(f"BC output is not empty: {output}. Choose a new directory.")
    dataset = load_demos(args.demo_dir)
    train_indices, validation_indices = dataset.split_episodes(args.seed)
    output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(args.torch_threads)
    set_random_seed(args.seed)
    normalizer = fit_normalizer(dataset, train_indices)

    # We train the actual SAC actor, not a second network with a fragile
    # weight-conversion step. The critic is unused during supervised learning.
    model = SAC(
        "MultiInputPolicy",
        normalizer,
        learning_rate=args.learning_rate,
        buffer_size=1,
        seed=args.seed,
        device="cpu",
        verbose=0,
    )
    actor = model.actor
    with torch.no_grad():
        # BC learns the mean action. Initialize a small, non-zero stochastic
        # exploration scale separately for the later SAC phase.
        actor.log_std.weight.zero_()
        actor.log_std.bias.fill_(np.log(args.policy_std))

    observations = tensor_observations(normalizer, dataset.observations, model.device)
    actions = torch.as_tensor(dataset.actions, device=model.device)
    rng = np.random.default_rng(args.seed)
    history = []
    best_loss = float("inf")
    best_state = None
    best_epoch = 0

    try:
        for epoch in range(1, args.epochs + 1):
            actor.set_training_mode(True)
            order = rng.permutation(train_indices)
            training_loss = 0.0
            for start in range(0, len(order), args.batch_size):
                batch_indices = order[start:start + args.batch_size]
                batch_observations = {}
                for key, values in observations.items():
                    batch_observations[key] = values[batch_indices]
                loss = imitation_loss(actor, batch_observations, actions[batch_indices])
                actor.optimizer.zero_grad()
                loss.backward()
                actor.optimizer.step()
                training_loss += float(loss.detach()) * len(batch_indices)

            actor.set_training_mode(False)
            held_out_loss = validation_loss(
                actor, observations, actions, validation_indices, args.batch_size
            )
            history.append({
                "epoch": epoch,
                "train_loss": training_loss / len(train_indices),
                "validation_loss": held_out_loss,
            })
            if held_out_loss < best_loss:
                best_loss = held_out_loss
                best_epoch = epoch
                best_state = deepcopy(actor.state_dict())
            if epoch == 1 or epoch % 10 == 0:
                logging.info("BC epoch %d: train=%.5f validation=%.5f", epoch,
                             history[-1]["train_loss"], held_out_loss)
            if args.patience and epoch - best_epoch >= args.patience:
                logging.info("No validation improvement for %d epochs; stopping BC.", args.patience)
                break

        actor.load_state_dict(best_state)
        model.save(str(output / "model.zip"))
        normalizer.save(str(output / "vec_normalize.pkl"))
        summary = {
            "status": "completed",
            "seed": args.seed,
            "dataset_sha256": dataset.fingerprint,
            "num_episodes": len(dataset.files),
            "num_transitions": len(dataset.actions),
            "train_episodes": sorted(np.unique(dataset.episode_ids[train_indices]).tolist()),
            "validation_episodes": sorted(np.unique(dataset.episode_ids[validation_indices]).tolist()),
            "episode_files": dataset.files,
            "best_epoch": best_epoch,
            "best_validation_loss": best_loss,
            "requested_epochs": args.epochs,
            "policy_std": args.policy_std,
            "learning_rate": args.learning_rate,
            "batch_size": args.batch_size,
            "torch_threads": args.torch_threads,
            "versions": {
                "torch": torch.__version__,
                "stable_baselines3": version("stable_baselines3"),
                "numpy": np.__version__,
            },
            "source_sha256": {},
            "normalization": "train-episode statistics, frozen, rewards unnormalized",
            "loss": "translation MSE plus binary open/close cross entropy",
            "history": history,
        }
        for module in ("robobutler.experiments.train_bc", "robobutler.demos.demo_dataset",
                       "robobutler.training.demonstration_sac"):
            source = source_file(module)
            summary["source_sha256"][source.name] = hashlib.sha256(source.read_bytes()).hexdigest()
        (output / "bc_metrics.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        logging.info("Saved BC actor from epoch %d to %s", best_epoch, output)
        return summary
    finally:
        normalizer.close()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=Path("out/bc"))
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--epochs", type=int, default=200)
    parser.add_argument("--batch-size", type=int, default=256)
    parser.add_argument("--learning-rate", type=float, default=3e-4)
    parser.add_argument("--policy-std", type=float, default=0.03)
    parser.add_argument("--patience", type=int, default=40)
    parser.add_argument("--torch-threads", type=int, default=2)
    args = parser.parse_args(argv)
    if args.seed < 0 or min(args.epochs, args.batch_size, args.torch_threads) < 1:
        parser.error("Seed must be non-negative; epochs, batch size and threads must be positive.")
    if not np.isfinite(args.learning_rate) or args.learning_rate <= 0:
        parser.error("Learning rate must be finite and positive.")
    if not np.isfinite(args.policy_std) or not 0 < args.policy_std < 1:
        parser.error("Policy standard deviation must be in (0, 1).")
    if args.patience < 0:
        parser.error("Patience must be non-negative (zero disables early stopping).")
    return args


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    train_bc(parse_args())


if __name__ == "__main__":
    main()

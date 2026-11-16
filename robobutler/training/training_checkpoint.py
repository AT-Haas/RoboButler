import json
import logging
import os
import shutil
import uuid
from datetime import datetime, timezone
from pathlib import Path

from stable_baselines3.common.callbacks import BaseCallback


STATE_FILENAME = "state.json"


def create_run_id():
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return f"{timestamp}_{uuid.uuid4().hex[:8]}"


def _read_state(path):
    try:
        with path.open("r", encoding="utf-8") as state_file:
            return json.load(state_file)
    except (OSError, json.JSONDecodeError):
        return None


def find_latest_checkpoint(checkpoints_dir, run_id, model_type):
    """Return the newest complete checkpoint for one logical training run."""
    run_checkpoints_dir = Path(checkpoints_dir) / run_id
    if not run_checkpoints_dir.is_dir():
        return None

    candidates = []
    for checkpoint_dir in run_checkpoints_dir.glob("step_*"):
        if not checkpoint_dir.is_dir():
            continue

        state = _read_state(checkpoint_dir / STATE_FILENAME)
        if not state or not state.get("complete"):
            continue
        if state.get("run_id") != run_id or state.get("model_type") != model_type:
            continue

        required_files = ["model.zip", "vec_normalize.pkl"]
        if model_type == "SAC":
            required_files.append("replay_buffer.pkl")
        if not all((checkpoint_dir / name).is_file() for name in required_files):
            continue

        candidates.append((int(state["num_timesteps"]), checkpoint_dir, state))

    if not candidates:
        return None

    _, checkpoint_dir, state = max(candidates, key=lambda candidate: candidate[0])
    return checkpoint_dir, state


def save_checkpoint_bundle(
    model,
    vec_env,
    checkpoints_dir,
    run_config,
    keep_checkpoints,
):
    """Atomically save everything required to continue training."""
    num_timesteps = int(model.num_timesteps)
    run_id = run_config["active_run_id"]
    run_checkpoints_dir = Path(checkpoints_dir) / run_id
    run_checkpoints_dir.mkdir(parents=True, exist_ok=True)

    checkpoint_name = f"step_{num_timesteps:012d}"
    checkpoint_dir = run_checkpoints_dir / checkpoint_name
    existing_state = _read_state(checkpoint_dir / STATE_FILENAME)
    if existing_state and existing_state.get("complete"):
        return checkpoint_dir

    temporary_dir = run_checkpoints_dir / f".{checkpoint_name}.{uuid.uuid4().hex}.tmp"
    temporary_dir.mkdir(parents=False, exist_ok=False)
    try:
        model.save(str(temporary_dir / "model.zip"))
        vec_env.save(str(temporary_dir / "vec_normalize.pkl"))
        if run_config["model_type"] == "SAC":
            model.save_replay_buffer(str(temporary_dir / "replay_buffer.pkl"))

        state = {
            "version": 1,
            "complete": True,
            "run_id": run_id,
            "num_timesteps": num_timesteps,
            "model_type": run_config["model_type"],
            "seed": run_config["seed"],
            "num_envs": run_config["num_envs"],
            "use_single_object": run_config["use_single_object"],
        }
        with (temporary_dir / STATE_FILENAME).open("w", encoding="utf-8") as state_file:
            json.dump(state, state_file, indent=2)

        os.replace(temporary_dir, checkpoint_dir)
    except BaseException:
        shutil.rmtree(temporary_dir, ignore_errors=True)
        raise

    completed_checkpoints = []
    for candidate in run_checkpoints_dir.glob("step_*"):
        state = _read_state(candidate / STATE_FILENAME)
        if state and state.get("complete") and state.get("run_id") == run_id:
            completed_checkpoints.append((int(state["num_timesteps"]), candidate))

    completed_checkpoints.sort(key=lambda item: item[0], reverse=True)
    for _, old_checkpoint in completed_checkpoints[keep_checkpoints:]:
        shutil.rmtree(old_checkpoint)

    logging.info("Saved resumable checkpoint to %s", checkpoint_dir)
    return checkpoint_dir


def save_policy_snapshot(checkpoint_dir, snapshots_dir):
    """Retain a policy for later evaluation, without keeping its replay buffer."""
    checkpoint_dir = Path(checkpoint_dir)
    snapshots_dir = Path(snapshots_dir)
    snapshots_dir.mkdir(parents=True, exist_ok=True)
    destination = snapshots_dir / checkpoint_dir.name
    if destination.is_dir():
        return destination

    temporary = snapshots_dir / f".{checkpoint_dir.name}.{uuid.uuid4().hex}.tmp"
    temporary.mkdir()
    try:
        for name in ("model.zip", "vec_normalize.pkl", STATE_FILENAME):
            shutil.copyfile(checkpoint_dir / name, temporary / name)
        os.replace(temporary, destination)
    except BaseException:
        shutil.rmtree(temporary, ignore_errors=True)
        raise
    return destination


class TrainingCheckpointCallback(BaseCallback):
    def __init__(
        self,
        checkpoint_frequency,
        checkpoints_dir,
        run_config,
        keep_checkpoints,
        snapshots_dir=None,
    ):
        super().__init__()
        self.checkpoint_frequency = checkpoint_frequency
        self.checkpoints_dir = Path(checkpoints_dir)
        self.run_config = run_config
        self.keep_checkpoints = keep_checkpoints
        self.snapshots_dir = snapshots_dir
        self.next_checkpoint = None

    def _on_training_start(self):
        completed_intervals = self.model.num_timesteps // self.checkpoint_frequency
        self.next_checkpoint = (completed_intervals + 1) * self.checkpoint_frequency

    def _on_step(self):
        if self.num_timesteps < self.next_checkpoint:
            return True

        checkpoint = save_checkpoint_bundle(
            model=self.model,
            vec_env=self.training_env,
            checkpoints_dir=self.checkpoints_dir,
            run_config=self.run_config,
            keep_checkpoints=self.keep_checkpoints,
        )
        if self.snapshots_dir is not None and self.num_timesteps < self.run_config["total_timesteps"]:
            save_policy_snapshot(checkpoint, self.snapshots_dir)
        while self.next_checkpoint <= self.num_timesteps:
            self.next_checkpoint += self.checkpoint_frequency
        return True

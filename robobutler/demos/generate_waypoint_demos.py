"""Generate and evaluate seeded waypoint demonstrations without training SAC."""

import argparse
from contextlib import redirect_stderr
from dataclasses import asdict
from datetime import datetime, timezone
from importlib.metadata import version
from io import StringIO
import hashlib
import json
import logging
import os
from pathlib import Path

from robobutler._paths import PROJECT_ROOT, source_file
import subprocess
import sys

import numpy as np

from robobutler.demos.waypoint_controller import WaypointConfig, WaypointController

LOGGER = logging.getLogger("waypoint_demos")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--num-episodes", type=int, default=10,
                        help="Number of attempted episodes, including failures.")
    parser.add_argument("--start-seed", type=int, default=100_000)
    parser.add_argument("--output-dir", type=Path, default=Path("out/waypoint_demos"))
    parser.add_argument("--max-episode-steps", type=int, default=200,
                        help="Keep 200 for direct comparison with the SAC task.")
    parser.add_argument("--action-noise-std", type=float, default=0.0,
                        help="Seeded translation noise in normalized action units.")
    parser.add_argument("--grasp-offset-z", type=float, default=0.015,
                        help="Gripper site height above the can origin, in meters.")
    parser.add_argument("--position-gain", type=float, default=1.0)
    parser.add_argument("--render", action="store_true")
    parser.add_argument("--save-failures", action="store_true",
                        help="Also save failed episodes, marked success=false.")
    parser.add_argument("--debug", action="store_true",
                        help="Log phase changes and waypoint tracking errors.")
    args = parser.parse_args(argv)
    if args.num_episodes < 1 or args.max_episode_steps < 1:
        parser.error("Episode count and time limit must be positive.")
    if args.start_seed < 0 or args.start_seed + args.num_episodes > 2**32:
        parser.error("Episode seeds must fit NumPy's unsigned 32-bit seed range.")
    if not np.isfinite(args.action_noise_std) or args.action_noise_std < 0:
        parser.error("Action noise must be finite and non-negative.")
    try:
        WaypointConfig(position_gain=args.position_gain, grasp_offset_z=args.grasp_offset_z)
    except ValueError as error:
        parser.error(str(error))
    return args


def _raw_env(env):
    while hasattr(env, "env"):
        env = env.env
    return env


def _grasped(raw):
    can = raw.objects[raw.object_to_id["can"]]
    finger_contact = raw._check_grasp(
        gripper=raw.robots[0].gripper,
        object_geoms=can.contact_geoms,
    )
    return bool(finger_contact)


def _arm_geometry(raw):
    arm = raw.robots[0].part_controllers["right"]
    if arm.input_type != "delta" or arm.impedance_mode != "fixed":
        raise ValueError("Waypoint teacher requires fixed-impedance delta OSC_POSE.")
    rotation = arm.origin_ori if arm.input_ref_frame == "base" else np.eye(3)
    scale = np.asarray(arm.output_max[:3], dtype=float)
    if not np.allclose(arm.output_min[:3], -scale):
        raise ValueError("Waypoint teacher requires symmetric OSC translation bounds.")
    can = raw.objects[raw.object_to_id["can"]]
    return scale, np.asarray(rotation), float(-can.bottom_offset[2])


def run_episode(env, config, seed, *, action_noise_std=0.0, render=False):
    observation, _ = env.reset(seed=seed)
    raw = _raw_env(env)
    scale, rotation, bottom = _arm_geometry(raw)
    controller = WaypointController(config, scale, rotation)
    controller.reset(
        observation,
        object_bottom_offset=bottom,
        seed=seed,
        noise_std=action_noise_std,
    )
    observations = {}
    for key, value in observation.items():
        observations[key] = [value.copy()]
    trace = {
        "actions": [],
        "rewards": [],
        "terminated": [],
        "truncated": [],
        "phases": [],
        "grasped": [],
        "success": [],
    }
    info = {"success": False}
    previous_phase = None
    reached_limit = False
    while True:
        grasped = _grasped(raw)
        action = controller.act(observation, grasped=grasped, success=info["success"])
        if controller.done:
            break
        if controller.phase != previous_phase:
            LOGGER.debug("seed=%d step=%d phase=%s can=%s target=%s", seed,
                          len(trace["actions"]), controller.phase,
                          np.round(observation["Can_pos"], 3), np.round(controller.target, 3))
            previous_phase = controller.phase
        phase = controller.phase
        observation, reward, terminated, truncated, info = env.step(action)
        for key, value in observation.items():
            observations[key].append(value.copy())
        trace["actions"].append(action.copy())
        trace["rewards"].append(reward)
        trace["terminated"].append(terminated)
        trace["truncated"].append(truncated)
        trace["phases"].append(phase)
        trace["grasped"].append(_grasped(raw))
        trace["success"].append(bool(info.get("success", False)))
        if render:
            env.render()
        if terminated or truncated:
            reached_limit = True
            break

    success = bool(controller.succeeded and info.get("success", False) and not _grasped(raw))
    failure = None
    if not success:
        if controller.failure_reason:
            failure = controller.failure_reason
        elif reached_limit:
            failure = "episode_time_limit_" + controller.phase
        else:
            failure = "controller_incomplete_" + controller.phase

    # Keep observations on BOTH sides of every action. The extra final row is
    # needed to reconstruct next_obs for the SAC replay buffer later.
    arrays = {}
    for key, values in observations.items():
        arrays[f"obs/{key}"] = np.asarray(values, dtype=np.float32)
    arrays["actions"] = np.asarray(trace["actions"], dtype=np.float32).reshape(-1, 4)
    arrays["rewards"] = np.asarray(trace["rewards"], dtype=np.float32)
    arrays["phases"] = np.asarray(trace["phases"], dtype="U16")
    for key in ("terminated", "truncated", "grasped", "success"):
        arrays[key] = np.asarray(trace[key], dtype=bool)
    metrics = {
        "seed": seed,
        "success": success,
        "failure_reason": failure,
        "steps": len(trace["actions"]),
        "return": float(np.sum(trace["rewards"])),
        "grasp_attempts": controller.attempts,
        "phases_reached": list(dict.fromkeys(trace["phases"])),
        "ever_grasped": bool(any(trace["grasped"])),
        "ever_task_success": bool(any(trace["success"])),
        "final_can_position": observation["Can_pos"].tolist(),
        "bin_position": controller.bin_position.tolist(),
        "translation_scale": scale.tolist(),
        "base_rotation": rotation.tolist(),
        "object_bottom_offset": bottom,
    }
    return arrays, metrics


def save_episode(path, arrays, metadata):
    # Numeric/unicode arrays only: np.load(..., allow_pickle=False) is supported.
    # T actions and T+1 observations preserve (obs[t], action[t], obs[t+1]).
    # Ending a demonstration early does not fabricate a Gym termination flag.
    with Path(path).open("xb") as stream:
        np.savez_compressed(stream, **arrays, metadata_json=np.asarray(json.dumps(metadata)))


def _git_state():
    root = PROJECT_ROOT
    try:
        sha = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
        dirty = bool(subprocess.check_output(["git", "status", "--porcelain"], cwd=root, text=True))
        return {"commit": sha, "dirty": dirty}
    except (OSError, subprocess.CalledProcessError):
        return {"commit": None, "dirty": None}


def generate(args):
    output = args.output_dir.resolve()
    if output.exists() and any(output.iterdir()):
        raise ValueError(f"Output directory is not empty: {output}. Choose a new directory.")
    output.mkdir(parents=True, exist_ok=True)
    # In sandboxed Windows sessions the package's own __pycache__ can be read-only.
    # Configure Numba before importing robosuite to avoid slow cache probing there.
    os.environ.setdefault("NUMBA_CACHE_DIR", str(PROJECT_ROOT / "out/numba_cache"))
    os.environ.setdefault("MUJOCO_GL", "glfw")
    LOGGER.info("Loading robosuite; Numba cache: %s", os.environ["NUMBA_CACHE_DIR"])
    with redirect_stderr(StringIO()):
        try:
            __import__("gym")  # optional legacy Gym banner during SB3 import
        except ImportError:
            pass
    from robobutler.env.panda_env_builder import PandaEnvBuilder

    config = WaypointConfig(position_gain=args.position_gain, grasp_offset_z=args.grasp_offset_z)
    summary = {
        "schema_version": 1, "teacher": "waypoint", "created_at": datetime.now(timezone.utc).isoformat(),
        "controller_config": asdict(config), "start_seed": args.start_seed,
        "num_requested_episodes": args.num_episodes,
        "max_episode_steps": args.max_episode_steps, "action_noise_std": args.action_noise_std,
        "save_failures": args.save_failures, "git": _git_state(),
        "python_version": sys.version.split()[0],
        "source_sha256": {
            source_file(module).name: hashlib.sha256(source_file(module).read_bytes()).hexdigest()
            for module in ("robobutler.demos.waypoint_controller", "robobutler.demos.generate_waypoint_demos",
                           "robobutler.env.panda_env_builder", "robobutler.env.gymnasium_wrapper")
        },
        "environment": {"name": "PickPlace", "robot": "Panda", "object": "can",
                        "single_object_mode": 2, "control_freq": 20, "reward_shaping": True},
        "versions": {name: version(name) for name in ("numpy", "robosuite", "mujoco", "gymnasium")},
        "observation_encoding": "obs/<key> has T+1 rows, actions has T rows; raw, unnormalized",
        "success_definition": "task success and no finger grasp for 5 final settle checks after retreat",
        "episodes": [], "status": "running",
    }
    manifest = output / "manifest.json"

    def write_manifest():
        summary["num_attempted_episodes"] = len(summary["episodes"])
        summary["success_count"] = sum(ep["success"] for ep in summary["episodes"])
        summary["success_rate"] = (summary["success_count"] / len(summary["episodes"])
                                   if summary["episodes"] else None)
        manifest.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    write_manifest()
    env = None
    try:
        env = PandaEnvBuilder(
            rank=1, log_dir=None, use_single_object=True, is_training_env=False,
            render=args.render, seed=args.start_seed, max_episode_steps=args.max_episode_steps,
        )()
        for index in range(args.num_episodes):
            seed = args.start_seed + index
            LOGGER.info("Episode %d/%d, seed=%d", index + 1, args.num_episodes, seed)
            arrays, metrics = run_episode(
                env, config, seed, action_noise_std=args.action_noise_std, render=args.render,
            )
            metrics["file"] = None
            if metrics["success"] or args.save_failures:
                name = f"episode_{index:04d}_seed_{seed}.npz"
                metrics["file"] = name
                save_episode(output / name, arrays, {"schema_version": 1, **metrics})
            summary["episodes"].append(metrics)
            write_manifest()
            LOGGER.info("seed=%d success=%s steps=%d return=%.2f reason=%s", seed,
                         metrics["success"], metrics["steps"], metrics["return"],
                         metrics["failure_reason"])
        summary["status"] = "completed"
    except KeyboardInterrupt:
        summary["status"] = "interrupted"
        LOGGER.info("Interrupted; completed episodes remain saved.")
    except Exception:
        summary["status"] = "failed"
        LOGGER.exception("Demonstration generation failed.")
        raise
    finally:
        write_manifest()
        if env is not None:
            env.close()
    LOGGER.info("Saved %d/%d successful demonstrations in %s", summary["success_count"],
                 summary["num_attempted_episodes"], output)
    return summary


def main():
    args = parse_args()
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    # Debug only our controller; root DEBUG floods the console with Numba IR.
    LOGGER.setLevel(logging.DEBUG if args.debug else logging.INFO)
    try:
        summary = generate(args)
    except ValueError as error:
        LOGGER.error("%s", error)
        return 2
    return 0 if summary["success_count"] else 1


if __name__ == "__main__":
    sys.exit(main())

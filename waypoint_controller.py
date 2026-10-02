"""Feedback-based state-space demonstrator for the single-can PickPlace task."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class WaypointConfig:
    # OSC_POSE maps an action of 1 to a 5 cm translation in the arm base frame.
    position_gain: float = 1.0
    max_action: float = 1.0
    position_tolerance: float = 0.01
    approach_clearance: float = 0.15
    transport_clearance: float = 0.22
    grasp_offset_z: float = 0.015
    release_clearance: float = 0.008
    retreat_distance: float = 0.16
    close_steps: int = 12
    open_steps: int = 12
    settle_steps: int = 10
    waypoint_timeout: int = 100
    grasp_timeout: int = 30
    max_grasp_attempts: int = 2

    def __post_init__(self):
        values = np.asarray(list(self.__dict__.values()), dtype=float)
        if not np.all(np.isfinite(values)):
            raise ValueError("Controller parameters must be finite.")
        if not 0 < self.max_action <= 1 or self.position_gain <= 0:
            raise ValueError("max_action must be in (0, 1] and gain must be positive.")
        for name in (
            "position_tolerance", "approach_clearance", "transport_clearance",
            "retreat_distance", "close_steps", "open_steps", "settle_steps",
            "waypoint_timeout", "grasp_timeout", "max_grasp_attempts",
        ):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive.")
        if self.release_clearance < 0 or self.grasp_timeout < self.close_steps:
            raise ValueError("Invalid release clearance or grasp timeout.")


class WaypointController:
    """Issue the same four actions as SAC, using privileged grasp feedback.

    No simulator states are teleported. The teacher uses object/bin positions,
    binary finger contact, object bottom offset, and the OSC reference frame.
    Actions are translation plus gripper: -1 opens, +1 closes.
    """

    def __init__(self, config=None, translation_scale=None, base_rotation=None):
        self.config = config or WaypointConfig()
        self.translation_scale = np.asarray(
            translation_scale if translation_scale is not None else [0.05] * 3,
            dtype=float,
        )
        self.base_rotation = np.asarray(
            base_rotation if base_rotation is not None else np.eye(3), dtype=float,
        )
        if self.translation_scale.shape != (3,) or not np.all(self.translation_scale > 0):
            raise ValueError("Translation scale must contain three positive values.")
        if self.base_rotation.shape != (3, 3) or not np.allclose(
            self.base_rotation.T @ self.base_rotation, np.eye(3), atol=1e-5
        ):
            raise ValueError("Base rotation must be an orthonormal 3x3 matrix.")
        self.phase = "uninitialized"

    def reset(self, observation, *, object_bottom_offset=0.06, seed=0, noise_std=0.0):
        if noise_std < 0 or not np.isfinite(noise_std):
            raise ValueError("noise_std must be finite and non-negative.")
        if object_bottom_offset <= 0:
            raise ValueError("object_bottom_offset must be positive.")
        self.rng = np.random.default_rng(seed)
        self.noise_std = noise_std
        self.initial_can = np.asarray(observation["Can_pos"], dtype=float).copy()
        self.bin_position = self.initial_can + np.asarray(observation["can_to_bin"])
        self.bottom_offset = object_bottom_offset
        # Clear the 10 cm bin walls with the bottom of the carried can.
        self.safe_can_z = max(
            self.initial_can[2] + self.config.approach_clearance,
            self.bin_position[2] + self.config.transport_clearance,
        )
        self.phase = "approach"
        self.phase_steps = 0
        self.attempts = 1
        self.failure_reason = None
        self.succeeded = False
        self.grasp_offset = np.array([0.0, 0.0, self.config.grasp_offset_z])
        self.hold_position = None
        self.target = self.initial_can + [0, 0, self.config.approach_clearance]
        self.lost_grasp_steps = 0
        self.success_steps = 0

    @property
    def done(self):
        return self.phase in {"done", "failed"}

    def _enter(self, phase):
        self.phase = phase
        self.phase_steps = 0
        self.lost_grasp_steps = 0

    def _fail(self, reason):
        self.failure_reason = reason
        self.phase = "failed"

    def _waypoint(self, eef, can):
        if self.phase == "approach":
            return np.array([can[0], can[1], self.safe_can_z + self.config.grasp_offset_z])
        if self.phase == "descend":
            return can + [0, 0, self.config.grasp_offset_z]
        if self.phase in {"close", "open", "settle"}:
            return self.hold_position.copy()
        if self.phase == "lift":
            return np.array([can[0], can[1], self.safe_can_z]) + self.grasp_offset
        if self.phase == "transfer":
            return np.array([*self.bin_position[:2], self.safe_can_z]) + self.grasp_offset
        if self.phase == "lower":
            # The bin position is its FLOOR, whereas Can_pos is the object's
            # origin. Add the bottom extent, then the measured gripper offset.
            object_goal = self.bin_position + [
                0, 0, self.bottom_offset + self.config.release_clearance
            ]
            return object_goal + self.grasp_offset
        if self.phase == "retreat":
            return self.hold_position + [0, 0, self.config.retreat_distance]
        return eef.copy()

    def act(self, observation, *, grasped=False, success=False):
        if self.phase == "uninitialized":
            raise RuntimeError("Call reset before requesting actions.")
        eef = np.asarray(observation["robot0_eef_pos"], dtype=float)
        can = np.asarray(observation["Can_pos"], dtype=float)
        if self.done:
            return np.array([0, 0, 0, -1], dtype=np.float32)

        self.target = self._waypoint(eef, can)
        reached = np.linalg.norm(self.target - eef) <= self.config.position_tolerance
        self.phase_steps += 1
        # Moving phases advance when the waypoint is reached. Gripper phases
        # also wait for physical contact/release; elapsed time alone is not a
        # reliable indication that the can is actually being carried.
        if self.phase == "approach" and reached:
            self._enter("descend")
        elif self.phase == "descend" and reached:
            self.hold_position = eef.copy()
            self._enter("close")
        elif self.phase == "close":
            if self.phase_steps >= self.config.close_steps and grasped:
                self.grasp_offset = eef - can
                self._enter("lift")
            elif self.phase_steps >= self.config.grasp_timeout:
                if self.attempts < self.config.max_grasp_attempts:
                    self.attempts += 1
                    self._enter("approach")
                else:
                    self._fail("grasp_not_detected")
        elif self.phase in {"lift", "transfer", "lower"}:
            if grasped:
                self.lost_grasp_steps = 0
            else:
                self.lost_grasp_steps += 1
            if self.lost_grasp_steps >= 5:
                self._fail("grasp_lost_" + self.phase)
            elif reached:
                if self.phase == "lift":
                    if can[2] < self.initial_can[2] + 0.05:
                        self._fail("object_not_lifted")
                    else:
                        self._enter("transfer")
                elif self.phase == "transfer":
                    self._enter("lower")
                else:
                    self.hold_position = eef.copy()
                    self._enter("open")
        elif self.phase == "open" and self.phase_steps >= self.config.open_steps:
            self._enter("retreat")
        elif self.phase == "retreat" and reached:
            self.hold_position = eef.copy()
            self.success_steps = 0
            self._enter("settle")
        elif self.phase == "settle":
            if success and not grasped:
                self.success_steps += 1
            else:
                self.success_steps = 0
            if self.phase_steps >= self.config.settle_steps:
                if self.success_steps >= 5:
                    self.succeeded = True
                    self._enter("done")
                else:
                    self._fail("placement_not_stable_after_release")

        if self.phase_steps >= self.config.waypoint_timeout and self.phase not in {
            "close", "open", "settle", "done", "failed"
        }:
            self._fail("waypoint_timeout_" + self.phase)

        self.target = self._waypoint(eef, can)
        delta_base = self.base_rotation.T @ (self.target - eef)
        translation = self.config.position_gain * delta_base / self.translation_scale
        # Noise is local to this teacher; it does not reseed simulator NumPy.
        if not self.done and self.noise_std:
            translation += self.rng.normal(0, self.noise_std, 3)
        translation = np.clip(translation, -self.config.max_action, self.config.max_action)
        gripper = 1.0 if self.phase in {"close", "lift", "transfer", "lower"} else -1.0
        if self.done:
            translation[:] = 0
        return np.asarray([*translation, gripper], dtype=np.float32)

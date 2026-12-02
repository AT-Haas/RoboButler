"""Physical milestones for evaluating a learned policy, not policy inputs."""

import numpy as np


class PlacementDiagnostics:
    def __init__(self, raw_env, initial_observation):
        self.raw_env = raw_env
        self.initial_height = float(initial_observation["Can_pos"][2])
        self.control_freq = float(getattr(raw_env, "control_freq", 20))
        self.first_grasp_step = None
        self.first_lift_step = None
        self.first_over_bin_step = None
        self.first_contact_loss_step = None
        self.first_released_in_bin_step = None
        self.first_stable_placement_step = None
        self.stable_steps = 0
        self.previous_grasped = False
        self.final_grasped = False
        self.final_in_bin = False
        self.final_position = None
        self.final_eef_distance = None
        self.max_lift_height = 0.0

    def update(self, step, observation, grasped, task_success):
        position = np.asarray(observation["Can_pos"], dtype=float)
        self.final_position = position.tolist()
        self.final_grasped = grasped
        self.max_lift_height = max(self.max_lift_height, float(position[2]) - self.initial_height)
        if "robot0_eef_pos" in observation:
            self.final_eef_distance = float(np.linalg.norm(observation["robot0_eef_pos"] - position))
        if grasped and self.first_grasp_step is None:
            self.first_grasp_step = step
        # A 5 cm rise after contact is a diagnostic threshold, not a new
        # task reward or success criterion. Contact can flicker during motion.
        if self.first_grasp_step is not None and position[2] >= self.initial_height + 0.05:
            if self.first_lift_step is None:
                self.first_lift_step = step
        if self.previous_grasped and not grasped and self.first_contact_loss_step is None:
            self.first_contact_loss_step = step

        can_id = self.raw_env.object_to_id["can"]
        if hasattr(self.raw_env, "target_bin_placements"):
            target = self.raw_env.target_bin_placements[can_id]
            half_widths = np.asarray(self.raw_env.bin_size[:2]) / 4.0
            over_bin = bool(np.all(np.abs(position[:2] - target[:2]) < half_widths))
            if self.first_lift_step is not None and over_bin and self.first_over_bin_step is None:
                self.first_over_bin_step = step
        if hasattr(self.raw_env, "not_in_bin"):
            self.final_in_bin = not bool(self.raw_env.not_in_bin(position, can_id))
        else:
            self.final_in_bin = task_success
        if self.final_in_bin and not grasped and self.first_released_in_bin_step is None:
            self.first_released_in_bin_step = step

        if task_success and not grasped:
            self.stable_steps += 1
        else:
            self.stable_steps = 0
        if self.stable_steps == 5 and self.first_stable_placement_step is None:
            self.first_stable_placement_step = step - 4
        self.previous_grasped = grasped

    def result(self, total_steps):
        success = self.stable_steps >= 5
        placement_step = total_steps - self.stable_steps + 1 if success else None
        # These labels describe the furthest unmet physical milestone. They
        # are heuristic summaries; a learned actor has no explicit phases.
        if success:
            failure_phase = None
        elif self.first_stable_placement_step is not None:
            failure_phase = "lost_stable_placement"
        elif self.first_grasp_step is None:
            failure_phase = "grasp"
        elif self.first_lift_step is None:
            failure_phase = "lift"
        elif self.first_over_bin_step is None:
            failure_phase = "transport"
        elif self.final_grasped:
            failure_phase = "release"
        elif self.final_in_bin:
            failure_phase = "retreat_or_settle"
        else:
            failure_phase = "placement"
        return {
            "ever_grasped": self.first_grasp_step is not None,
            "success": success,
            "failure_phase": failure_phase,
            "first_grasp_step": self.first_grasp_step,
            "first_lift_step": self.first_lift_step,
            "first_over_bin_step": self.first_over_bin_step,
            "first_contact_loss_step": self.first_contact_loss_step,
            "first_released_in_bin_step": self.first_released_in_bin_step,
            "first_stable_placement_step": self.first_stable_placement_step,
            "final_stable_placement_step": placement_step,
            "placement_seconds": placement_step / self.control_freq if success else None,
            "final_stable_steps": self.stable_steps,
            "max_lift_height_m": self.max_lift_height,
            "final_grasped": self.final_grasped,
            "final_in_bin": self.final_in_bin,
            "final_can_position": self.final_position,
            "final_eef_distance_m": self.final_eef_distance,
        }

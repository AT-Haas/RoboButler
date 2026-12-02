"""SAC with persistent demonstrations and an optional imitation anchor."""

import numpy as np
import torch
from torch.nn import functional as F

from stable_baselines3 import SAC
from stable_baselines3.common.buffers import DictReplayBuffer
from stable_baselines3.common.type_aliases import DictReplayBufferSamples
from stable_baselines3.common.utils import polyak_update

from robobutler.demos.demo_dataset import load_demos


def actor_gradient_norm(loss, parameters):
    """Measure a loss component without filling or changing optimizer gradients."""
    gradients = torch.autograd.grad(loss, parameters, retain_graph=True, allow_unused=True)
    # The BC loss does not depend on the actor's log-standard-deviation head.
    norms = [gradient.detach().norm() for gradient in gradients if gradient is not None]
    return torch.stack(norms).norm().item() if norms else 0.0


def imitation_loss(actor, observations, actions):
    mean, _, _ = actor.get_action_dist_params(observations)
    predicted_translation = torch.tanh(mean[:, :3])
    translation_loss = F.mse_loss(predicted_translation, actions[:, :3])

    # Opening and closing are two distinct decisions. A binary loss avoids
    # treating a half-open gripper as a good compromise between the two.
    close_target = (actions[:, 3] + 1.0) / 2.0
    gripper_loss = F.binary_cross_entropy_with_logits(2.0 * mean[:, 3], close_target)
    return translation_loss + gripper_loss


class DemoReplayBuffer(DictReplayBuffer):
    """Keep demos outside the online ring buffer so they cannot be overwritten."""

    def __init__(self, *args, demo_dir, demo_ratio=0.5, **kwargs):
        super().__init__(*args, **kwargs)
        if not 0 < demo_ratio <= 1:
            raise ValueError("demo_ratio must be in (0, 1].")
        self.demo_ratio = demo_ratio
        self.demos = load_demos(demo_dir)

        if set(self.demos.observations) != set(self.observation_space.spaces):
            raise ValueError("Demo observation keys do not match the SAC environment.")
        for key, space in self.observation_space.spaces.items():
            if self.demos.observations[key].shape[1:] != space.shape:
                raise ValueError(f"Demo shape does not match the environment for {key}.")
        if self.action_space.shape != (4,):
            raise ValueError("The waypoint dataset requires four-dimensional actions.")

    def sample_demos(self, batch_size, env=None):
        indices = np.random.randint(len(self.demos.actions), size=batch_size)
        observations = {}
        next_observations = {}
        for key in self.demos.observations:
            observations[key] = self.demos.observations[key][indices]
            next_observations[key] = self.demos.next_observations[key][indices]

        # Store raw observations/rewards, just as SB3 does for online data.
        # Normalization happens exactly once, when the batch is sampled.
        observations = self._normalize_obs(observations, env)
        next_observations = self._normalize_obs(next_observations, env)
        rewards = self._normalize_reward(self.demos.rewards[indices, None], env)

        # Time-limit truncations still bootstrap. Ending the teacher recording
        # after success also does NOT turn the last transition into a terminal.
        dones = self.demos.terminated[indices, None].astype(np.float32)
        actions = self.demos.actions[indices]
        actions = 2.0 * (actions - self.action_space.low) / (
            self.action_space.high - self.action_space.low
        ) - 1.0

        return DictReplayBufferSamples(
            observations={key: self.to_torch(value) for key, value in observations.items()},
            next_observations={key: self.to_torch(value) for key, value in next_observations.items()},
            actions=self.to_torch(actions),
            rewards=self.to_torch(rewards),
            dones=self.to_torch(dones),
        )

    def sample(self, batch_size, env=None):
        if self.size() == 0:
            return self.sample_demos(batch_size, env)

        demo_count = max(1, round(batch_size * self.demo_ratio))
        if demo_count >= batch_size:
            return self.sample_demos(batch_size, env)
        demo_batch = self.sample_demos(demo_count, env)
        online_batch = super().sample(batch_size - demo_count, env)

        observations = {}
        next_observations = {}
        for key in demo_batch.observations:
            observations[key] = torch.cat(
                [demo_batch.observations[key], online_batch.observations[key]]
            )
            next_observations[key] = torch.cat(
                [demo_batch.next_observations[key], online_batch.next_observations[key]]
            )
        return DictReplayBufferSamples(
            observations=observations,
            next_observations=next_observations,
            actions=torch.cat([demo_batch.actions, online_batch.actions]),
            rewards=torch.cat([demo_batch.rewards, online_batch.rewards]),
            dones=torch.cat([demo_batch.dones, online_batch.dones]),
        )


class DemonstrationSAC(SAC):
    def __init__(self, *args, bc_weight=10.0, bc_anchor_steps=100_000,
                 actor_lr_scale=0.1, **kwargs):
        self.bc_weight = bc_weight
        self.bc_anchor_steps = bc_anchor_steps
        self.actor_lr_scale = actor_lr_scale
        self._last_gradient_log_bucket = None
        super().__init__(*args, **kwargs)

    def train(self, gradient_steps, batch_size=64):
        # Adapted from SB3 2.7's SAC.train (MIT; licenses/SB3_LICENSE.txt).
        # The important change is ONE actor update using SAC loss + BC loss.
        # Separate Adam steps can work against each other through momentum.
        if gradient_steps <= 0:
            return
        self.policy.set_training_mode(True)
        optimizers = [self.actor.optimizer, self.critic.optimizer]
        if self.ent_coef_optimizer is not None:
            optimizers.append(self.ent_coef_optimizer)
        self._update_learning_rate(optimizers)
        for group in self.actor.optimizer.param_groups:
            group["lr"] *= self.actor_lr_scale

        fraction_remaining = 0.0
        if self.bc_anchor_steps > 0:
            fraction_remaining = max(0.0, 1.0 - self.num_timesteps / self.bc_anchor_steps)
        weight = self.bc_weight * fraction_remaining
        actor_losses = []
        sac_losses = []
        critic_losses = []
        bc_losses = []
        alphas = []

        for update in range(gradient_steps):
            batch = self.replay_buffer.sample(batch_size, env=self._vec_normalize_env)
            if self.use_sde:
                self.actor.reset_noise()
            policy_actions, log_probability = self.actor.action_log_prob(batch.observations)
            log_probability = log_probability.reshape(-1, 1)

            if self.ent_coef_optimizer is not None:
                alpha = self.log_ent_coef.detach().exp()
                entropy_loss = -(self.log_ent_coef * (
                    log_probability + self.target_entropy
                ).detach()).mean()
                self.ent_coef_optimizer.zero_grad()
                entropy_loss.backward()
                self.ent_coef_optimizer.step()
            else:
                alpha = self.ent_coef_tensor
            alphas.append(float(alpha))

            # Bellman target: reward now + discounted value of the next state.
            # The target critic and target actions do not receive gradients.
            with torch.no_grad():
                next_actions, next_log_probability = self.actor.action_log_prob(batch.next_observations)
                next_values = torch.cat(
                    self.critic_target(batch.next_observations, next_actions), dim=1
                ).min(dim=1, keepdim=True).values
                next_values -= alpha * next_log_probability.reshape(-1, 1)
                targets = batch.rewards + self.gamma * (1.0 - batch.dones) * next_values

            predicted_values = self.critic(batch.observations, batch.actions)
            critic_loss = sum(F.mse_loss(value, targets) for value in predicted_values) / 2.0
            self.critic.optimizer.zero_grad()
            critic_loss.backward()
            self.critic.optimizer.step()

            # SAC asks for high Q and some entropy. BC asks the same actor to
            # retain the demonstrated behavior while the critic is still new.
            policy_values = torch.cat(
                self.critic(batch.observations, policy_actions), dim=1
            ).min(dim=1, keepdim=True).values
            sac_loss = (alpha * log_probability - policy_values).mean()
            actor_loss = sac_loss
            weighted_bc_loss = None
            if weight > 0:
                demo_batch = self.replay_buffer.sample_demos(batch_size, self._vec_normalize_env)
                bc_loss = imitation_loss(self.actor, demo_batch.observations, demo_batch.actions)
                weighted_bc_loss = weight * bc_loss
                actor_loss = actor_loss + weighted_bc_loss
                bc_losses.append(float(bc_loss.detach()))

            # Scalar loss magnitudes don't measure how strongly each term
            # pulls on the actor. Inspect gradients periodically without
            # taking a separate optimizer step or drawing another batch.
            log_bucket = self.num_timesteps // 2_000
            if log_bucket != self._last_gradient_log_bucket:
                parameters = tuple(parameter for parameter in self.actor.parameters()
                                   if parameter.requires_grad)
                sac_norm = actor_gradient_norm(sac_loss, parameters)
                bc_norm = actor_gradient_norm(weighted_bc_loss, parameters) if weighted_bc_loss is not None else 0.0
                self.logger.record("train/sac_actor_grad_norm", sac_norm)
                self.logger.record("train/weighted_bc_actor_grad_norm", bc_norm)
                self._last_gradient_log_bucket = log_bucket

            self.actor.optimizer.zero_grad()
            actor_loss.backward()
            self.actor.optimizer.step()
            actor_losses.append(float(actor_loss.detach()))
            sac_losses.append(float(sac_loss.detach()))
            critic_losses.append(float(critic_loss.detach()))

            if update % self.target_update_interval == 0:
                polyak_update(self.critic.parameters(), self.critic_target.parameters(), self.tau)
                polyak_update(self.batch_norm_stats, self.batch_norm_stats_target, 1.0)

        self._n_updates += gradient_steps
        self.logger.record("train/n_updates", self._n_updates, exclude="tensorboard")
        self.logger.record("train/actor_loss", float(np.mean(actor_losses)))
        self.logger.record("train/sac_actor_loss", float(np.mean(sac_losses)))
        self.logger.record("train/critic_loss", float(np.mean(critic_losses)))
        self.logger.record("train/ent_coef", float(np.mean(alphas)))
        self.logger.record("train/bc_anchor_weight", weight)
        bc_loss_mean = float(np.mean(bc_losses)) if bc_losses else 0.0
        self.logger.record("train/weighted_bc_actor_loss", weight * bc_loss_mean)
        if bc_losses:
            self.logger.record("train/bc_anchor_loss", bc_loss_mean)


def warm_up_critic(model, gradient_steps):
    """Fit the new critic while keeping the already trained actor unchanged."""
    model.policy.set_training_mode(True)
    for _ in range(gradient_steps):
        batch = model.replay_buffer.sample_demos(model.batch_size, model.get_vec_normalize_env())
        with torch.no_grad():
            next_actions, next_log_prob = model.actor.action_log_prob(batch.next_observations)
            target_values = torch.cat(
                model.critic_target(batch.next_observations, next_actions), dim=1
            )
            target_values = target_values.min(dim=1, keepdim=True).values
            if model.log_ent_coef is not None:
                alpha = model.log_ent_coef.exp()
            else:
                alpha = model.ent_coef_tensor
            target_values -= alpha * next_log_prob.reshape(-1, 1)
            targets = batch.rewards + model.gamma * (1.0 - batch.dones) * target_values

        values = model.critic(batch.observations, batch.actions)
        loss = sum(F.mse_loss(value, targets) for value in values) / 2.0
        model.critic.optimizer.zero_grad()
        loss.backward()
        model.critic.optimizer.step()
        polyak_update(model.critic.parameters(), model.critic_target.parameters(), model.tau)

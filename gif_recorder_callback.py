import os
import logging
import numpy as np
import imageio
from stable_baselines3.common.callbacks import BaseCallback


class GifRecorderCallback(BaseCallback):
    def __init__(self, verbose=0):
        super().__init__(verbose)
        self.frames = []
        self.episode_counter = 0
        self.eval_env = None  # Custom attribute for manual loop

    def _on_step(self) -> bool:
        if self.eval_env is None:
            return False

        try:
            # Drill down to find the simulator
            robosuite_env = self.eval_env.envs[0].unwrapped.env
            sim = robosuite_env.sim
        except AttributeError:
            return True

        # Render frame
        frame = sim.render(height=512, width=512, camera_name="frontview")
        frame = np.flipud(frame)
        self.frames.append(frame)
        return True

    def _on_rollout_end(self) -> None:
        pass

    def save_gif(self, filename_prefix="eval"):
        if not self.frames:
            return

        self.episode_counter += 1
        DIR = "./out/media"
        os.makedirs(DIR, exist_ok=True)
        filename = f"{DIR}/{filename_prefix}.gif"
        logging.info(f"  Saving GIF to {filename}...")
        imageio.mimsave(filename, self.frames, fps=20)
        self.frames = []
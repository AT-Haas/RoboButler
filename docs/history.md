# Project history: exploratory PPO and SAC runs

Before the demonstration-based pipeline, RoboButler trained PPO and SAC from scratch
with robosuite's shaped reward and the state-based observations and 4-D actions
described in the [README](../README.md). The individual configurations varied, each
was trained once, and there was no held-out evaluation, so these are exploratory
observations rather than estimates of performance.

![SAC policy from the exploratory phase placing the can](../phase1_artifacts/media/pickplace_can_eval.gif)

*One of the exploratory SAC runs that learned to place the can.*

Both algorithms reliably learned partial behaviors such as grasping or lifting. Full
placement was much less stable. Two of seven SAC attempts produced placement behavior,
and none of the PPO runs did.

| Run | Observed behavior | Outcome |
|-------|-------------------|---------|
| SAC 1 | Lifting | Did not learn placement |
| SAC 2 | Lift and place | Placement emerged after roughly 800k steps |
| SAC 3 | Lift and place | Placement emerged earlier, but remained seed-sensitive |
| PPO 1 | Grasping | Repeatedly pushed the can into the table |
| PPO 2 | Lifting | Stable partial behavior, no placement |

![Exploratory PPO and SAC learning curves](../phase1_artifacts/media/learning_curves.png)

The curves are single runs with different configurations, without confidence
intervals. They should not be read as a general comparison between PPO and SAC. The
robosuite benchmark similarly reports that SAC from scratch makes only slow progress
on longer-horizon tasks such as PickPlace
([Zhu et al., 2020](https://arxiv.org/abs/2009.12293)).

These observations motivated the later work: reproducible multi-seed training, a
scripted teacher for demonstrations, BC, and SAC fine-tuning from the BC policy.

The models, normalization statistics and TensorBoard logs of these runs are in
`phase1_artifacts/models/`, and `python scripts/plot_learning_curve.py` redraws the
learning curves from `phase1_artifacts/media/learning_curve_data/` into
`out/figures/`.

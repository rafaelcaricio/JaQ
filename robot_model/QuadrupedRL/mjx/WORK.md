# MJX Training and Verification Guide (Updated)

Canonical reference:
- `robot_model/QuadrupedRL/docs/MJX_TRAINING_PLAYBOOK.md` (experiment protocol, tuning guidance, acceptance gates)

## What This Covers

Current RL pipeline for JaQ in `robot_model/QuadrupedRL/mjx/` using:
- MuJoCo MJX physics
- Brax PPO
- Direct joint residual control (`JaqDirectEnv`)

This guide reflects current code assumptions after curriculum, reward, termination, and verifier updates.

## Quick Start

```bash
cd /Users/rafaelcaricio/development/JaQ_robotdog/robot_model/QuadrupedRL
source /Users/rafaelcaricio/development/JaQ_robotdog/.venv/bin/activate
```

Production hardware baseline: NVIDIA RTX 4060 (commands below are tuned around this profile).

### 1. Flat baseline (staged training)

```bash
PYTHONPATH=./ PYTHONUNBUFFERED=1 python mjx/train_mjx.py \
  --env direct \
  --terrain flat \
  --num-envs 512 \
  --num-timesteps 30000000 \
  --learning-rate 1e-4 \
  --entropy-cost 0.008 \
  --stage2-timesteps 30000000 \
  --stage2-learning-rate 5e-5 \
  --stage2-entropy-cost 0.003 \
  --curriculum-steps 4000 \
  --run-name v17_flat_staged
```

### 2. Wave fine-tune from flat checkpoint

```bash
PYTHONPATH=./ PYTHONUNBUFFERED=1 python mjx/train_mjx.py \
  --env direct \
  --terrain wave \
  --terrain-scale 0.03 \
  --num-envs 512 \
  --num-timesteps 20000000 \
  --learning-rate 1e-4 \
  --entropy-cost 0.008 \
  --stage2-timesteps 20000000 \
  --stage2-learning-rate 5e-5 \
  --stage2-entropy-cost 0.003 \
  --curriculum-steps 4000 \
  --restore checkpoints_mjx/<flat_run>/final_model \
  --run-name v17_wave_staged
```

### 3. Verify behavior

```bash
# Flat defaults: min-survival-ratio=1.0
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model --episodes 10

# Terrain defaults: min-survival-ratio=0.7
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model \
  --terrain wave --terrain-scale 0.03 --episodes 10
```

Strict legacy profile:

```bash
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model \
  --episodes 10 --min-survival-ratio 1.0 \
  --circle-radius-min 0.20 --circle-radius-max 1.0
```

## Current Assumptions

### Policy and observations

- Actor obs: 48 dims
- Critic obs: 95 dims (privileged)
- Network: `(512, 256, 128)` ELU for both actor and critic
- `--normalize-observations` must match between training and evaluation

### Reward structure

- Positive rewards are not multiplied by `dt`
- Penalties are multiplied by `dt`
- Includes explicit cross-track penalty (`cross_track_vel`) to reduce lateral drift

### Curriculum and randomization

- Command range ramps from `cmd_curriculum_min_scale` to full range over `curriculum_steps`
- Action delay ramps to `max_action_delay` (0..2 supported)
- Perturbation force ramps to `perturb_max_force`
- Default stop command probability is `0.05`

### Termination

- Roll/pitch thresholds configurable via `--max-roll-deg`, `--max-pitch-deg`
- Terrain defaults in training script are 40/40 degrees; flat defaults are 30/30
- Torso contact uses grace window (`--torso-contact-grace-steps`, default `3`)

### LR scheduling

- `--lr-schedule linear` is not supported in this path (Brax PPO logging issue)
- Use staged training (`--stage2-*`) for effective LR/entropy decay

## Key Direct-Env Knobs

Training flags added in `mjx/train_mjx.py`:

- Curriculum:
  - `--curriculum-steps`
  - `--cmd-curriculum-min-scale`
  - `--perturb-curriculum-min-scale`
- Commands and perturbations:
  - `--stop-probability`
  - `--cmd-resample-time`
  - `--max-action-delay`
  - `--perturb-max-force`
- Termination:
  - `--max-roll-deg`
  - `--max-pitch-deg`
  - `--torso-contact-grace-steps`
- Staged fine-tune:
  - `--stage2-timesteps`
  - `--stage2-learning-rate`
  - `--stage2-entropy-cost`

## Verifier Defaults and Meaning

`mjx/verify_policy.py` now uses:

- `min_survival_ratio`: default `1.0` on flat, `0.7` on non-flat terrain
- `circle_radius_min`: default `0.15`
- `circle_radius_max`: default `1.1`
- Moving-leg validation for locomotion:
  - `moving_min_leg_clearance_p95`: `0.006` (robust mean clearance metric)
  - `moving_min_leg_air_ratio`: `0.25`
  - `moving_min_leg_air_time`: `0.06`
- In-place turn smoothness thresholds:
  - `turn_max_wrong_dir_ratio`: `0.12`
  - `turn_max_yaw_rate_std`: `0.55`
  - `turn_max_yaw_acc_rms`: `16.0`
  - `turn_max_action_jerk`: `0.08`
  - `turn_max_yaw_rate_rmse`: `0.55`
- Circle smoothness thresholds:
  - `circle_max_wrong_dir_ratio`: `0.18`
  - `circle_max_yaw_rate_std`: `0.60`
  - `circle_max_yaw_acc_rms`: `16.0`
  - `circle_max_action_jerk`: `0.10`
  - `circle_max_yaw_rate_rmse`: `0.55`
- `stand_stability_threshold`: default `0.05`
- NaN-safe metric handling for non-turning episodes
- Fixed-command evaluation that updates obs after forcing command
- Stand stability metric based on centered position jitter (not raw XY spread)

## Troubleshooting

### Strong forward speed but poor straightness

- Increase cross-track penalty weight in `mjx/jaq_direct_env.py` (`REWARD_WEIGHTS['cross_track_vel']`)
- Lower perturbation strength or lengthen curriculum

### Terrain survival poor despite good motion metrics

- Increase `--torso-contact-grace-steps`
- Increase `--max-roll-deg`/`--max-pitch-deg` modestly
- Reduce `--perturb-max-force` for early terrain runs

### Evaluation appears static or weak

- Check `--normalize-observations` matches training exactly

## Key Files

- `robot_model/QuadrupedRL/mjx/jaq_direct_env.py`: direct env, rewards, curriculum, termination
- `robot_model/QuadrupedRL/mjx/train_mjx.py`: PPO training entrypoint and staged training
- `robot_model/QuadrupedRL/mjx/verify_policy.py`: behavioral verifier and thresholds
- `robot_model/QuadrupedRL/mjx/evaluate_mjx.py`: headless/viewer evaluation
- `robot_model/QuadrupedRL/mjx/policy_utils.py`: inference construction and normalization path

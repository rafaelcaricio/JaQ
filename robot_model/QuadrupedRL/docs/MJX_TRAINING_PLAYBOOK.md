# JaQ MJX Training Playbook for RL Scientists and Engineers

This document is the operational guide for training robust JaQ locomotion policies with the current MJX direct-control stack.

Scope:
- `mjx/train_mjx.py`
- `mjx/jaq_direct_env.py`
- `mjx/verify_policy.py`

Use this as the source of truth for experiment design, tuning decisions, and acceptance criteria.

## 1. Training Goal and Success Definition

Primary goal:
- Learn a direct-control policy that tracks velocity and yaw commands with low drift and high survival on flat and wave terrain.

Minimum success bar for a candidate policy:
1. Flat verification: strong pass profile with `--episodes 10` and default flat verifier settings.
2. Wave verification: strong pass profile with `--episodes 10` and default terrain verifier settings.
3. No normalization mismatch between training and evaluation.

Recommended acceptance gate (team default):
1. Flat: at least `8/10` pass.
2. Wave: at least `7/10` pass.
3. Multi-seed stability: pass bar met on at least 2 out of 3 seeds.

## 2. Current Pipeline Assumptions

Policy and observation:
- Actor: 48 dims
- Critic: 95 dims
- Network: `(512, 256, 128)` ELU
- Production hardware baseline: NVIDIA RTX 4060

Environment behavior:
- Direct action: 12 residual joints scaled by `0.25`
- Reward convention: positive terms no `dt`, penalty terms with `dt`
- Includes explicit cross-track penalty (`cross_track_vel`) for drift suppression
- Curriculum ramps command magnitude, delay, and perturbation strength
- Termination uses roll/pitch thresholds plus torso-contact grace

Verifier behavior:
- 10 scenarios (forward/backward/turn/circle/stand/fast)
- Default survival requirement:
  - flat: `min-survival-ratio=1.0`
  - wave/perlin: `min-survival-ratio=0.7`
- Default circle radius upper bound: `1.1`
- Stand stability uses centered jitter metric

## 3. Reproducibility Protocol

Before running:
1. Pin branch/commit hash in your run notes.
2. Record JAX/Brax/MuJoCo versions.
3. Record complete CLI command and random seed.
4. Save training log and verifier output to files.

Run naming convention:
- `<phase>_<terrain>_s<seed>_<date>`
- Example: `flat_stage_s2_20260211`

Mandatory artifacts per run:
1. `checkpoints_mjx/<run>/final_model`
2. `runs_mjx/<run>/events...`
3. `verify_flat_<run>.txt`
4. `verify_wave_<run>.txt`

Cross-machine handoff (remote training machine -> local analysis machine):
1. Copy `final_model`, run logs, and verifier outputs together.
2. Keep identical normalization/eval flags between machines.
3. Re-run local verification before comparing candidates.

## 4. Recommended Training Protocol

### Phase A: Flat staged baseline

Run 3 seeds (`0, 1, 2`) with staged schedule:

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
  --seed <seed> \
  --run-name flat_stage_s<seed>
```

### Phase B: Wave fine-tune

Take top 1-2 flat seeds, then fine-tune on wave:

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
  --seed <seed> \
  --run-name wave_stage_s<seed>
```

### Phase C: Verify

```bash
# Flat
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model --episodes 10 \
  | tee verify_flat_<run>.txt

# Wave
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model \
  --terrain wave --terrain-scale 0.03 --episodes 10 \
  | tee verify_wave_<run>.txt
```

## 5. Metrics to Monitor While Training

Use TensorBoard for:
1. `eval/episode_reward`: general learning progress.
2. `eval/avg_episode_length`: proxy for stability and survival.
3. `training/sps`: throughput regressions.

Use verifier for behavior:
1. Forward/backward tracking and straightness.
2. Turn sign correctness and in-place drift.
3. Circle completion and radius.
4. Stand stability and drift.
5. Survival under task conditions.

## 6. Tuning Decision Tree

### Symptom A: High speed but large lateral drift

Actions:
1. Increase `cross_track_vel` penalty magnitude in `mjx/jaq_direct_env.py`.
2. Lower perturbation stress early:
   - increase `--curriculum-steps`
   - reduce `--perturb-max-force`
3. Increase terrain-stage duration before aggressive hardening.

### Symptom B: Good tracking but low survival on wave

Actions:
1. Increase `--torso-contact-grace-steps` (for terrain fine-tune).
2. Increase `--max-roll-deg` and/or `--max-pitch-deg` modestly.
3. Reduce `--perturb-max-force` and grow it later.

### Symptom C: Weak turning behavior (yaw tests fail)

Actions:
1. Increase emphasis on angular tracking in reward weights.
2. Ensure command curriculum is not too conservative too long.
3. Check that command ranges include the tested yaw values.

### Symptom D: Static behavior or very weak movement

Actions:
1. Verify normalization flag consistency:
   - if trained with `--normalize-observations`, evaluate with it.
2. Increase entropy in stage 1 (`--entropy-cost`).
3. Confirm restore checkpoint is from compatible architecture.

### Symptom E: Strong seed variance

Actions:
1. Always evaluate at least 3 seeds per candidate setup.
2. Prefer configs with better median, not just best single run.
3. Increase stage duration if convergence is noisy.

## 7. Parameter Guardrails

Recommended safe ranges for direct env tuning:
- `--curriculum-steps`: `2000` to `12000`
- `--perturb-max-force`: `1.5` to `3.5`
- `--max-action-delay`: `1` to `2`
- `--stop-probability`: `0.02` to `0.08`
- `--torso-contact-grace-steps`: `2` to `6`
- `--max-roll-deg`, `--max-pitch-deg`:
  - flat: `28` to `35`
  - wave: `35` to `50`

Staged optimization defaults:
- Stage 1: `lr=1e-4`, `entropy=0.008`
- Stage 2: `lr=5e-5`, `entropy=0.003`

## 8. Verification Profiles

Default operational profile:
- Flat: strict survival (`1.0`)
- Terrain: realistic survival (`0.7`)

Strict profile (regression gate):

```bash
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model \
  --episodes 10 --min-survival-ratio 1.0 \
  --circle-radius-min 0.20 --circle-radius-max 1.0
```

Use strict profile for release comparisons or when investigating regressions.
The default verifier profile already includes turn-smoothness and leg-air/clearance checks.

## 9. Experiment Table Template

Track experiments in a simple table:

| Run | Seed | Terrain | Restore | Stage1/2 Steps | Flat Pass | Wave Pass | Notes |
|-----|------|---------|---------|----------------|-----------|-----------|-------|
| wave_stage_s0 | 0 | wave | flat_stage_s0 | 20M/20M | 8/10 | 7/10 | baseline |

## 10. Practical Notes

1. `--lr-schedule linear` is not supported in this script path; use staged training.
2. Terrain MJX compile can be significantly slower than flat.
3. Verify on both flat and wave before deciding a winner.
4. Keep one baseline config stable while testing one change at a time.
5. RunPod/RTX 4090 should be treated as optional overflow capacity, not the default production path.

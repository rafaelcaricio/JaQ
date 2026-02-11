# JaQ Training Guide (Legacy Tianshou Path)

This document is archived for legacy experiments.

## Current Recommended Path

Use the MJX direct-policy pipeline for all new JaQ training:

- `robot_model/QuadrupedRL/docs/MJX_TRAINING_PLAYBOOK.md` (canonical training-science playbook)
- `robot_model/QuadrupedRL/mjx/train_mjx.py` (training entrypoint)
- `robot_model/QuadrupedRL/mjx/verify_policy.py` (behavioral verification)

Quick commands (current path):

```bash
cd /Users/rafaelcaricio/development/JaQ_robotdog/robot_model/QuadrupedRL
source /Users/rafaelcaricio/development/JaQ_robotdog/.venv/bin/activate

# Flat staged baseline
jaq-train --env direct --terrain flat --num-envs 512 \
  --num-timesteps 30000000 --learning-rate 1e-4 --entropy-cost 0.008 \
  --stage2-timesteps 30000000 --stage2-learning-rate 5e-5 --stage2-entropy-cost 0.003 \
  --curriculum-steps 4000 --run-name flat_stage_s0

# Wave fine-tune
jaq-train --env direct --terrain wave --terrain-scale 0.03 --num-envs 512 \
  --num-timesteps 20000000 --learning-rate 1e-4 --entropy-cost 0.008 \
  --stage2-timesteps 20000000 --stage2-learning-rate 5e-5 --stage2-entropy-cost 0.003 \
  --curriculum-steps 4000 --restore checkpoints_mjx/flat_stage_s0/final_model \
  --run-name wave_stage_s0

# Verification (10-test suite)
jaq-verify --env direct --checkpoint checkpoints_mjx/wave_stage_s0/final_model --episodes 10
jaq-verify --env direct --checkpoint checkpoints_mjx/wave_stage_s0/final_model \
  --terrain wave --terrain-scale 0.03 --episodes 10
```

## Legacy Scope (This File)

Legacy Tianshou flow (for reproducibility of old runs only):

- Trainer: `example/loct/train_jaq.py`
- Task config: `example/jaq_loct.yaml`
- Typical command:

```bash
PYTHONPATH=./ python example/loct/train_jaq.py \
  --task example/jaq_loct.yaml \
  --run-name jaq_legacy
```

Legacy artifacts are not directly comparable to the current MJX direct verifier thresholds without additional calibration.

# RunPod GPU Training for JaQ MJX (Optional Burst Capacity)

Production training baseline is NVIDIA RTX 4060.
Use RunPod when you need temporary overflow capacity, faster iteration bursts, or parallel seed sweeps.

Canonical training protocol:
- `robot_model/QuadrupedRL/docs/MJX_TRAINING_PLAYBOOK.md`

## Prerequisites

- Docker installed locally
- Docker Hub account (or another container registry)
- RunPod.io account with credits

## 1. Build & Push Docker Image

From the `QuadrupedRL/` directory (one level up from `runpod/`):

```bash
cd robot_model/QuadrupedRL

# Build (the Dockerfile is in runpod/ but context is QuadrupedRL/)
docker build -t rafaelcaricio/jaq-mjx:latest -f runpod/Dockerfile .

# Test locally (optional, requires nvidia-docker)
docker run --gpus all --rm -it rafaelcaricio/jaq-mjx:latest \
  python -c "import jax; print(jax.devices())"

# Push to Docker Hub
docker login
docker push rafaelcaricio/jaq-mjx:latest
```

## 2. Create RunPod Network Volume

1. Go to [RunPod Storage](https://www.runpod.io/console/user/storage)
2. Create a new **Network Volume**:
   - Name: `jaq-training`
   - Size: 10 GB (checkpoints are small)
   - Region: pick the cheapest region with your preferred GPU availability

## 3. Create RunPod Template

1. Go to [RunPod Templates](https://www.runpod.io/console/user/templates)
2. Create a new template:

| Field | Value |
|-------|-------|
| Name | `jaq-mjx-training` |
| Container Image | `rafaelcaricio/jaq-mjx:latest` |
| Container Disk | 20 GB |
| Volume Mount | `/workspace` |
| HTTP Ports | `6006` |
| TCP Ports | `22` |
| Env Vars | `PYTHONUNBUFFERED=1` |

## 4. Deploy a Pod

1. Go to [RunPod GPU Cloud](https://www.runpod.io/console/gpu-cloud)
2. Select your target GPU (RTX 4090 and RTX 3090 are common options)
3. Use your `jaq-mjx-training` template
4. Attach the `jaq-training` network volume
5. Deploy

## 5. Run Training

SSH into the pod (connection info on RunPod dashboard) or use the web terminal:

```bash
cd /app

# Flat staged baseline
jaq-train --env direct --terrain flat --num-envs 2048 \
  --num-timesteps 30000000 --learning-rate 1e-4 --entropy-cost 0.008 \
  --stage2-timesteps 30000000 --stage2-learning-rate 5e-5 --stage2-entropy-cost 0.003 \
  --curriculum-steps 4000 \
  --checkpoint-dir /workspace/persist/checkpoints_mjx \
  --logdir /workspace/persist/runs_mjx \
  --seed 0 \
  --run-name flat_stage_s0

# Wave fine-tune from flat checkpoint
jaq-train --env direct --terrain wave --terrain-scale 0.03 --num-envs 2048 \
  --num-timesteps 20000000 --learning-rate 1e-4 --entropy-cost 0.008 \
  --stage2-timesteps 20000000 --stage2-learning-rate 5e-5 --stage2-entropy-cost 0.003 \
  --curriculum-steps 4000 \
  --checkpoint-dir /workspace/persist/checkpoints_mjx \
  --logdir /workspace/persist/runs_mjx \
  --restore /workspace/persist/checkpoints_mjx/flat_stage_s0/final_model \
  --seed 0 \
  --run-name wave_stage_s0
```

Recommended: run at least 3 seeds (`0,1,2`) and keep per-run verification logs.

Verification example:

```bash
jaq-verify --env direct \
  --checkpoint /workspace/persist/checkpoints_mjx/wave_stage_s0/final_model \
  --episodes 10 | tee /workspace/persist/verify_flat_wave_stage_s0.txt

jaq-verify --env direct \
  --checkpoint /workspace/persist/checkpoints_mjx/wave_stage_s0/final_model \
  --terrain wave --terrain-scale 0.03 --episodes 10 \
  | tee /workspace/persist/verify_wave_wave_stage_s0.txt
```

## 6. Monitor with TensorBoard

```bash
# On the pod
tensorboard --logdir /workspace/persist/runs_mjx --host 0.0.0.0 --port 6006 &
```

Then open the HTTP port 6006 URL from the RunPod dashboard (click "Connect" > HTTP 6006).

## 7. Retrieve Checkpoints

Checkpoints are saved to the network volume at `/workspace/persist/checkpoints_mjx/` and persist across pod restarts.

```bash
# From your local machine
scp -P <port> -r root@<pod-ip>:/workspace/persist/checkpoints_mjx/<run-name> ./checkpoints_mjx/

# Or use rsync
rsync -avz -e "ssh -p <port>" root@<pod-ip>:/workspace/persist/checkpoints_mjx/ ./checkpoints_mjx/
```

Also copy verification logs and TensorBoard runs:

```bash
rsync -avz -e "ssh -p <port>" root@<pod-ip>:/workspace/persist/runs_mjx/ ./runs_mjx/
rsync -avz -e "ssh -p <port>" root@<pod-ip>:/workspace/persist/verify_*.txt ./
```

## 8. When You Change Code

Since the code is baked into the Docker image, rebuild and push when you make changes:

```bash
cd robot_model/QuadrupedRL
docker build -t rafaelcaricio/jaq-mjx:latest -f runpod/Dockerfile .
docker push rafaelcaricio/jaq-mjx:latest
```

Then restart the pod (or create a new one) to pick up the new image. Checkpoints on the network volume are preserved.

## Cost Estimate

| GPU | ~Price/hr | 100M steps | Notes |
|-----|-----------|------------|-------|
| RTX 4060 (local baseline) | local | baseline | Production default |
| RTX 4090 | $0.34 | ~15-20 min | Optional burst |
| RTX 3090 | $0.22 | ~25-35 min | Budget option |
| H100 SXM | $3.29 | ~5-8 min | Overkill for this model |

# RunPod GPU Training for JaQ MJX

Run RL training on RunPod.io with an RTX 4090 (~$0.34/hr) for 4-6x speedup over a local RTX 4060.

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
   - Region: pick the cheapest one with RTX 4090 availability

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
2. Select **RTX 4090** (or similar)
3. Use your `jaq-mjx-training` template
4. Attach the `jaq-training` network volume
5. Deploy

## 5. Run Training

SSH into the pod (connection info on RunPod dashboard) or use the web terminal:

```bash
cd /app

# Full training run (~15-20 min on RTX 4090 for 100M steps)
jaq-train --env direct --num-envs 2048 --num-timesteps 100000000 \
  --run-name jaq_4090_run1

# Quick smoke test first
jaq-train --env direct --num-envs 2048 --num-timesteps 100000
```

## 6. Monitor with TensorBoard

```bash
# On the pod
tensorboard --logdir /app/runs_mjx --host 0.0.0.0 --port 6006 &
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
| RTX 4090 | $0.34 | ~15-20 min | Recommended |
| RTX 3090 | $0.22 | ~25-35 min | Budget option |
| H100 SXM | $3.29 | ~5-8 min | Overkill for this model |

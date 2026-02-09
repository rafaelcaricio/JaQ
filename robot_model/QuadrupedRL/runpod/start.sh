#!/bin/bash
set -e

# Start SSH daemon for RunPod web terminal / SSH access
/usr/sbin/sshd

echo "============================================"
echo "  JaQ MJX Training Container"
echo "============================================"

# Print JAX + GPU info
python -c "
import jax
print(f'JAX version: {jax.__version__}')
print(f'Devices: {jax.devices()}')
print(f'GPU count: {jax.device_count()}')
"

# Set up persistent storage on RunPod network volume
PERSIST_DIR="/workspace/persist"
mkdir -p "$PERSIST_DIR/checkpoints_mjx" "$PERSIST_DIR/runs_mjx"

# Symlink checkpoints and TensorBoard logs to network volume
ln -sfn "$PERSIST_DIR/checkpoints_mjx" /app/checkpoints_mjx
ln -sfn "$PERSIST_DIR/runs_mjx" /app/runs_mjx

echo ""
echo "Checkpoints -> $PERSIST_DIR/checkpoints_mjx"
echo "TensorBoard -> $PERSIST_DIR/runs_mjx"
echo ""
echo "Example commands:"
echo "  # Full training (RTX 4090, ~2048 envs)"
echo "  jaq-train --env direct --num-envs 2048 --num-timesteps 100000000 --run-name jaq_4090_run1"
echo ""
echo "  # Quick smoke test"
echo "  jaq-train --env direct --num-envs 2048 --num-timesteps 100000"
echo ""
echo "  # TensorBoard"
echo "  tensorboard --logdir /app/runs_mjx --host 0.0.0.0 --port 6006 &"
echo ""
echo "  # Copy checkpoints to local machine"
echo "  scp -r root@<pod-ip>:/workspace/persist/checkpoints_mjx/ ."
echo ""
echo "============================================"
echo "  Ready! SSH in or use RunPod web terminal."
echo "============================================"

# Keep container alive
sleep infinity

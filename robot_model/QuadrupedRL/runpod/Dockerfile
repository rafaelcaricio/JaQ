FROM nvidia/cuda:12.6.3-cudnn-devel-ubuntu24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV PYTHONUNBUFFERED=1

# System deps
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3.12 python3.12-venv python3.12-dev \
    openssh-server tmux curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Make python3.12 the default
RUN update-alternatives --install /usr/bin/python3 python3 /usr/bin/python3.12 1 && \
    update-alternatives --install /usr/bin/python python /usr/bin/python3.12 1

# Install uv
COPY --from=ghcr.io/astral-sh/uv:latest /uv /uvx /usr/local/bin/

# SSH setup for RunPod
RUN mkdir -p /var/run/sshd && \
    echo "PermitRootLogin yes" >> /etc/ssh/sshd_config && \
    echo "PasswordAuthentication yes" >> /etc/ssh/sshd_config

# Copy project source
WORKDIR /app
COPY pyproject.toml .
COPY mjx/ mjx/
COPY cpg/ cpg/
COPY tasks/ tasks/
COPY qdpgym/ qdpgym/

# Install dependencies with CUDA support
RUN uv venv /app/.venv && \
    VIRTUAL_ENV=/app/.venv uv pip install -e ".[cuda]"

# Put venv on PATH
ENV VIRTUAL_ENV=/app/.venv
ENV PATH="/app/.venv/bin:$PATH"

# Copy startup script
COPY runpod/start.sh /start.sh
RUN chmod +x /start.sh

EXPOSE 22 6006

CMD ["/start.sh"]

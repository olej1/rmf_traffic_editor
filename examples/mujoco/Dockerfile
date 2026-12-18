FROM ros:jazzy-ros-base-noble

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        assimp-utils python3-pil python3-venv ros-jazzy-rmf-dev \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m venv --system-site-packages /opt/mujoco-venv \
    && /opt/mujoco-venv/bin/python -m pip install --no-cache-dir mujoco==3.5.0

WORKDIR /workspace

# From this dockerfile the image of the container is built:
# ROS 2 version of the gui_panel tracker. Layers go from "changes never" to
# "changes often", so editing a node only rebuilds the last few seconds.

# Must be declared before the first FROM so Stage 2's FROM ${BASE_IMAGE} can see it.
# Defaults to "deps" (builds Stage 1 normally on any fresh PC).
# Set BASE_IMAGE=ros2-deps:latest in your local docker-compose.override.yml to skip Stage 1.
ARG BASE_IMAGE=deps

# ---- stage 1: the heavy Python dependencies (minutes, but cached) ----
FROM ros:lyrical-ros-base AS deps
ENV PYTHONUNBUFFERED=1 \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_NO_CACHE_DIR=1
# libgl1 + libglib2.0-0: needed by opencv (comes with ultralytics)
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip libgl1 libglib2.0-0 ros-lyrical-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
    
# GPU wheels by default. For CPU-only build with:
#   docker compose build --build-arg TORCH_INDEX=https://download.pytorch.org/whl/cu126/ for nvidea gpu, or
ARG TORCH_INDEX=https://download.pytorch.org/whl/cu126/
RUN pip install torch torchvision --index-url ${TORCH_INDEX}
COPY requirements.txt /app/requirements.txt
# --ignore-installed for typing_extensions: Ubuntu installed it with apt, and pip
# cannot uninstall an apt package to upgrade it.
RUN pip install --ignore-installed typing_extensions \
    && pip install -r /app/requirements.txt

# ---- stage 2: our code ----
# Uses ros2-deps:latest if BASE_IMAGE is set in docker-compose.override.yml, otherwise falls back to Stage 1 ("deps").
FROM ${BASE_IMAGE} AS app

# Lazy-loaded runtime dependencies needed by Ultralytics .track() and TensorRT export
RUN pip install --no-cache-dir "lap>=0.5.12" nvidia-modelopt

# Install rqt_graph for ROS 2 node/topic visualization
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rqt \
        ros-${ROS_DISTRO}-rqt-graph \
        libxcb-cursor0 \
    && rm -rf /var/lib/apt/lists/*

# The ROS 2 package with the nodes, built with colcon like any ROS package.
COPY containers/backend /app/ws/src/code_example
COPY containers/drone_interfaces /app/ws/src/drone_interfaces

# This sources the base ROS 2 environment; ${ROS_DISTRO} is defined by FROM ros:lyrical-ros-base
# Keep build/ intact so --symlink-install hooks in install/ can resolve Python paths.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && cd /app/ws \
    && colcon build --symlink-install --event-handlers console_direct-

COPY scripts /app/scripts
COPY entrypoint.sh /app/entrypoint.sh
RUN chmod +x /app/entrypoint.sh
WORKDIR /app
ENTRYPOINT ["/app/entrypoint.sh"]
CMD ["ros2", "launch", "code_example", "example.launch.py"]

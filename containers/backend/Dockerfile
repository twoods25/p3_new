#From this dockerfile the image of the container is build:
# ROS 2 version of the gui_panel tracker. Layers go from "changes never" to
# "changes often", so editing a node only rebuilds the last few seconds.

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
#   docker compose build --build-arg TORCH_INDEX=https://download.pytorch.org/whl/cpu
ARG TORCH_INDEX=https://download.pytorch.org/whl/cu128
RUN pip install torch torchvision --index-url ${TORCH_INDEX}
COPY requirements.txt /app/requirements.txt
# --ignore-installed for typing_extensions: Ubuntu installed it with apt, and pip
# cannot uninstall an apt package to upgrade it.
RUN pip install --ignore-installed typing_extensions \
    && pip install -r /app/requirements.txt

# ---- stage 2: our code ----
FROM deps AS app
# The ROS 2 package with the nodes, built with colcon like any ROS package.  replace "containers/ros2" with the path to the container, and make it source for the image
COPY containers/backend /app/ws/src/code_example
COPY containers/drone_interfaces /app/ws/src/drone_interfaces

# This sources the base ROS 2 environment; ${ROS_DISTRO} is defined by FROM ros:lyrical-ros-base
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && cd /app/ws \
    && colcon build --event-handlers console_direct- \
    && rm -rf build log
COPY scripts /app/scripts
COPY entrypoint.sh /app/entrypoint.sh
RUN chmod +x /app/entrypoint.sh
WORKDIR /app
ENTRYPOINT ["/app/entrypoint.sh"]
CMD ["ros2", "launch", "code_example", "example.launch.py"]

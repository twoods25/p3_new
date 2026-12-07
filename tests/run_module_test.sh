#!/bin/bash
# Runs one module test script in the stack image, against the repo's current code, isolated
# (no network, own ROS domain, no camera). Usage: tests/run_module_test.sh mt7_lock_node.py
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
mkdir -p "$REPO/tests/results" "$REPO/tests/results/recordings"
docker run --rm --network none --ipc host --user "$(id -u):$(id -g)" \
  -e ROS_DOMAIN_ID=77 -e HOME=/tmp -e PYTHONPATH=/src -e PYTHONUNBUFFERED=1 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_DEFAULT_PROFILES_FILE=/etc/fastdds_shm.xml \
  -v "$REPO/fastdds_shm.xml:/etc/fastdds_shm.xml:ro" \
  -v "$REPO/containers/backend:/src:ro" -v "$REPO/tests:/tests:ro" \
  -v "$REPO/tests/results:/results" -v "$REPO/tests/results/recordings:/app/recordings" \
  --entrypoint bash p3_new-ros2:latest -c \
  'source /opt/ros/$ROS_DISTRO/setup.bash && source /app/ws/install/setup.bash && export PYTHONPATH=/src:$PYTHONPATH && python3 -c "import code_example.lockClass as m; print(\"code from\", m.__file__)" && python3 /tests/'"$1"

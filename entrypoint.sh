#!/bin/bash
set -e

source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [ -f "/app/ws/install/setup.bash" ]; then
  source "/app/ws/install/setup.bash"
fi

if [ "$BUILD_ENGINE" = "1" ]; then
  python3 /app/scripts/build_engines.py
fi
exec "$@"

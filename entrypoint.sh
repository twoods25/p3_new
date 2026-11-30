#!/bin/bash
set -e

source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [ -f "/app/ws/install/setup.bash" ]; then
  source "/app/ws/install/setup.bash"
fi

exec "$@"


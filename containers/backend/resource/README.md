## Why this folder exists

ROS 2 (`ament_python`) requires an empty marker file matching the package name (`resource/code_example`). During `colcon build`, this file is copied into ROS 2's central package index (`ament_index`) so tools like `ros2 run` and `ros2 launch` can find the package instantly without scanning the filesystem.

**Do not delete the empty `code_example` file in this directory.**

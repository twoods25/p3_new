## Why `__init__.py` exists

`__init__.py` marks this directory as a Python package so `setuptools` and ROS 2 (`colcon build`) can discover, 
bundle, and import the ROS 2 nodes (`my_publisher.py` and `my_subscriber.py`) when running `ros2 run` or `ros2 launch`.

**Do not delete `__init__.py` (it is intentionally empty).**

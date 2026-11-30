## Why `example.launch.py` exists

ROS 2 launch files configure and start multiple nodes at once with a single command (`ros2 launch code_example example.launch.py`). 

Here, `example.launch.py` simultaneously launches both `my_publisher` and `my_subscriber` inside the container, eliminating the need to open separate terminals or run multiple `ros2 run` commands manually.

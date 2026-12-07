# Build and start containers using Docker Compose:
docker compose up -d --build

# or this for build
docker compose --profile ros build         

# And this for start
docker compose --profile ros up

# Start a specific service using a profile (optional):                       (USE THIS ONE, start a specific container "--profile ros, database, frontend, see .yaml", and then it shuts it down when the terminal end)
docker compose --profile ros up ros2

# Run a standalone container from a built image (useful for quick, isolated tests):             (--rm removes container after) (-it opens interative terminal)
docker run -it --rm <nameofimage>:latest

# Alternatively use && rmi (removes image aswell) (Optional):
docker run -it --rm <nameofimage>:latest && docker rmi <nameofimage>:latest
    
## Docker remove ALL IMAGES and ps
docker compose --profile "*" down --rmi local

### Getting file tree in powershell
tree /f /a

# CD tobias commands
cd C:\Users\tobia\Documents\GitHub\docker-ros2
cd /mnt/c/Users/tobia/Documents/GitHub/docker-ros2

# OPen bash to container replace "ros2" with container name
docker exec -it ros2 bash

# Or open a bash going through the entrypoint.sh (THIS IS THE MOST COMMONLY USED)
docker exec -it ros2 /app/entrypoint.sh bash

##### THIS NEW one is should be used, due to the --build with yolo/tensor engine
# Takes 10+ min = Run once, and most is cached so it rebuilds faster after.
docker compose up --build ros2

# If you want faster build time build this image first, then it loads way faster. downside you need 50gb of space:
docker build --target deps -t ros2-deps:latest -f containers/backend/Dockerfile .
# Up side 10 sec instead of 12 min

# Docker run RQT graph 
docker compose exec ros2 bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash && ros2 run rqt_graph rqt_graph'
# Works only in ubuntu environments.......
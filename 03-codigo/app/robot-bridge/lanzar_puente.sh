#!/bin/bash
# Solo el puente (21/11), igual que arrancar_pi.sh
source /opt/ros/jazzy/setup.bash
cd ~/arturito-bridge-0.9.0 || exit 1
unset ROS_STATIC_PEERS
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST exec /home/r2d2/arturito-bridge-0.4.1/.venv/bin/python run_pi.py --source ros2 \
  --physical-manual --host 127.0.0.1 --port 18006 --data-dir /home/r2d2/arturito-bridge-0.4.0/data > bridge.log 2>&1 < /dev/null

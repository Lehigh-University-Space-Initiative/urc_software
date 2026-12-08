#!/bin/bash
# Entrypoint of the urc_science image: starts the pigpio daemon, then the Science nodes
#
# With no arguments, starts all five nodes (science_launch.py). With a node name first,
# starts only that node, and the rest of the arguments go to it, for example:
#   spectrometer_node --ros-args -p device:=0
# Running the image with `--entrypoint bash` skips this script for debugging

# Starting pigpiod for science_node's motors; if the Pi itself already runs one, the
# second copy cannot claim port 8888 and exits, and science_node uses the Pi's copy instead
pigpiod 2>/dev/null || echo "pigpiod did not start here (one may already be running on the Pi)"

# Syntax: `set -u` is not used because the ROS setup scripts read unset variables
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

# exec replaces this shell, so Ctrl+C and `docker stop` reach ROS directly
case "$1" in
    *_node) exec ros2 run science_urc "$@" ;;
    *)      exec ros2 launch science_urc science_launch.py "$@" ;;
esac

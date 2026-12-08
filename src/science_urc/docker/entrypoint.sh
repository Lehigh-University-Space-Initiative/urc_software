#!/bin/bash
# Entrypoint of the urc_science image: starts the pigpio daemon, then the Science nodes
#
# Any arguments are passed to `ros2 launch` (for example a launch argument), and
# running the image with `--entrypoint bash` skips this script for debugging

# Starting pigpiod for science_node's motors; if the Pi itself already runs one, the
# second copy cannot claim port 8888 and exits, and science_node uses the Pi's copy instead
pigpiod 2>/dev/null || echo "pigpiod did not start here (one may already be running on the Pi)"

# Syntax: `set -u` is not used because the ROS setup scripts read unset variables
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

# exec replaces this shell, so Ctrl+C and `docker stop` reach ros2 launch directly
exec ros2 launch science_urc science_launch.py "$@"

#!/bin/sh
# Starts the Science Module software on the Science Raspberry Pi
#
# Uses the Science-only image built by softwareUpdate/scienceBuild.sh (urc_science), which
# starts the pigpio daemon and then science_launch.py (all five Science nodes)
#
# Flags:
#   -it          interactive; the container stops when this terminal closes
#   --net=host   share the Pi's network so ROS can reach the main computer and base station
#   --privileged gives the container the serial port, GPIO, /dev/mem (pigpio), and USB cameras
#                (VERIFY on the Pi: replace with specific --device flags once the device list is known)

docker run --rm --name urc_science -it --net=host --privileged urc_science

#!/bin/sh
# Starts the Science Module software on the Science Raspberry Pi
#
# Uses the Science-only image built by softwareUpdate/scienceBuild.sh (urc_science), which
# starts the pigpio daemon and then the Science nodes
#
# Usage:
#   ./src/science_urc/launch/launchScript.sh                      all five nodes
#   ./src/science_urc/launch/launchScript.sh spectrometer_node    only one node
#   ./src/science_urc/launch/launchScript.sh spectrometer_node --ros-args -p device:=0
#
# Flags:
#   -it          interactive; the container stops when this terminal closes
#   --net=host   share the Pi's network so ROS can reach the main computer and base station
#   --privileged gives the container the serial port, GPIO, /dev/mem (pigpio), and USB cameras
#   -v /dev:/dev shares the Pi's /dev, so shortcuts like /dev/serial0 exist in the container
#                and cameras plugged in after start appear
#                (VERIFY on the Pi: replace --privileged and this mount with specific --device flags
#                once the device list is known)

docker run --rm --name urc_science -it --net=host --privileged -v /dev:/dev urc_science "$@"

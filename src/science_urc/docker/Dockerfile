# Science-only Docker image for the Science Raspberry Pi (image name: urc_science)
#
# Installs only what science_urc needs (ROS 2 base, serial, OpenCV, NumPy, GPIO, HX711, pigpio)
# and builds only the science_urc package, instead of the full rover image (no MoveIt, GUI, CAN).
#
# Build from the repo root (softwareUpdate/scienceBuild.sh does this):
#   docker image build -t urc_science -f src/science_urc/docker/Dockerfile .
# Run on the Pi:
#   src/science_urc/launch/launchScript.sh

FROM ros:humble-ros-base-jammy

# Installing build tools and the Science Python libraries that Ubuntu packages
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    git \
    python3-dev \
    python3-pip \
    python3-colcon-common-extensions \
    python3-serial \
    python3-opencv \
    python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Building the pigpio daemon (pigpiod) from the repo's libs/pigpio submodule
# science_node's motor driver talks to this daemon; the container's entrypoint starts it
# The last step of `make install` is ldconfig, which crashes under QEMU arm64 emulation (CI) but
# not on a real Pi; so a failed install is tolerated only if the daemon and library were installed,
# and LD_LIBRARY_PATH lets pigpiod find libpigpio without the ldconfig cache
COPY libs/pigpio /opt/pigpio
RUN cd /opt/pigpio && make \
    && (make install || echo "make install did not finish (expected only under QEMU); checking files") \
    && test -x /usr/local/bin/pigpiod \
    && test -e /usr/local/lib/libpigpio.so.1
ENV LD_LIBRARY_PATH=/usr/local/lib

# Installing the Pi-only Python libraries that Ubuntu does not package
#   RPi.GPIO: soil probe RS-485 direction pin and the HX711 load cell pins
#   hx711:    load cell driver used by weight_sensor.py (same source as the Confluence testing guide)
#   pigpio:   Python client for the pigpio daemon
RUN pip3 install --no-cache-dir RPi.GPIO pigpio "git+https://github.com/tatobari/hx711py.git"

# Building only the science_urc package
WORKDIR /ros2_ws
COPY src/science_urc src/science_urc
RUN . /opt/ros/humble/setup.sh && colcon build --merge-install --packages-select science_urc

COPY src/science_urc/docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

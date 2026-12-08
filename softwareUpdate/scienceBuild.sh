#!/bin/sh
# Builds the Science-only Docker image (urc_science) for the Science Raspberry Pi
#
# Run on the Science Pi from anywhere:
#   ./softwareUpdate/scienceBuild.sh
#
# Steps:
#   1. Fetch only the pigpio submodule (the other submodules are for the full rover image)
#   2. Build src/science_urc/docker/Dockerfile, which installs only the Science dependencies
#
# Exit codes: 0 success, 1 the submodule fetch failed, 2 the image build failed

# $0 is this script's path; cd'ing to the repo root makes the relative paths below work from anywhere
cd "$(dirname "$0")/.."

if ! git submodule update --init libs/pigpio; then
    echo "\033[31mCould not fetch libs/pigpio (is the Pi online?)\033[0m"
    exit 1
fi

if ! docker image build -t urc_science -f src/science_urc/docker/Dockerfile .; then
    echo "\033[31mScience image build failed!\033[0m"
    exit 2
fi

echo "\033[32mScience image built! Start it with src/science_urc/launch/launchScript.sh\033[0m"

#!/usr/bin/env bash
D457_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$D457_ROOT/sdk/python:$D457_ROOT${PYTHONPATH:+:$PYTHONPATH}"
# Use the official V4L2/HID backend with S600's kernel drivers. The separately
# built Python binding has the same SDK ABI; do not select the RSUSB library.
export LD_LIBRARY_PATH="/opt/ros/jazzy/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
export ROS_LOCALHOST_ONLY=1
export RCUTILS_LOGGING_USE_STDOUT=0
export RCUTILS_COLORIZED_OUTPUT=0

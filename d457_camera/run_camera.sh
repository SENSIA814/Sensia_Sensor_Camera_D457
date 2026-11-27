#!/usr/bin/env bash
set -e
source "$(dirname -- "$0")/env.sh"
cd "$D457_ROOT"
python3 -u -m d457_camera.ready
exec ros2 launch realsense2_camera rs_launch.py camera_name:=d457 camera_namespace:=camera "config_file:=$D457_ROOT/d457_camera/camera.yaml"

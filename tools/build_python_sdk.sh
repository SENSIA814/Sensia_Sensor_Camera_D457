#!/usr/bin/env bash
# Run on S600 after installing the matching official ROS SDK package.
set -euo pipefail
task_root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
sdk_version=2.59.1
installed_version="$(dpkg-query -W -f='${Version}' ros-jazzy-librealsense2)"
if [[ "$installed_version" != "$sdk_version"-* ]]; then
  echo "Expected ros-jazzy-librealsense2 $sdk_version; found $installed_version" >&2
  exit 1
fi
sudo apt-get install --no-install-recommends build-essential cmake pkg-config git curl \
  python3-dev python3-numpy libusb-1.0-0-dev libudev-dev libssl-dev libglfw3-dev
mkdir -p "$task_root/vendor" "$task_root/sdk/python"
archive="$task_root/vendor/librealsense-$sdk_version.tar.gz"
curl --fail --location --retry 3 \
  "https://codeload.github.com/realsenseai/librealsense/tar.gz/refs/tags/v$sdk_version" -o "$archive"
printf '%s  %s\n' '8de92d31412c272b62fc14b830bb17e5c16d6adda6d1c156009ebdfb4aa02f20' "$archive" | sha256sum --check -
tar -xzf "$archive" -C "$task_root/vendor"
cmake -S "$task_root/vendor/librealsense-$sdk_version" -B "$task_root/build-sdk" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_PYTHON_BINDINGS=ON \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DBUILD_EXAMPLES=OFF \
  -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_GLSL_EXTENSIONS=OFF -DBUILD_TOOLS=OFF \
  -DFORCE_RSUSB_BACKEND=ON -DBUILD_ROSBAG2=OFF -DBUILD_WITH_DDS=OFF \
  -DBUILD_WITH_CUDA=OFF -DCHECK_FOR_UPDATES=OFF -DENABLE_AI_ASSISTANT=OFF -DENABLE_STATS=OFF
cmake --build "$task_root/build-sdk" --target pyrealsense2 -j "${D457_BUILD_JOBS:-4}"
# Install only the Python binding. Runtime loads the official V4L2/HID library.
cp -a "$task_root"/build-sdk/Release/pyrealsense2*.so* "$task_root/sdk/python/"
sudo install -m 644 "$task_root/vendor/librealsense-$sdk_version/config/99-realsense-libusb.rules" /etc/udev/rules.d/99-realsense-libusb.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=8086 --attr-match=idProduct=0b5c
set +u
source "$task_root/d457_camera/env.sh"
python3 -c 'import pyrealsense2 as rs; print("Python SDK:", rs.__version__)'

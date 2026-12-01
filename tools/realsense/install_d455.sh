#!/usr/bin/env bash
# Install a matching ROS Humble RealSense SDK/wrapper and USB permissions.
set -euo pipefail
setup_directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ${EUID} -ne 0 ]]; then
  exec sudo -- /bin/bash "${BASH_SOURCE[0]}" "$@"
fi
source /etc/os-release
if [[ "${ID}" != ubuntu || "${VERSION_ID}" != 22.04 ]]; then
  echo 'This installer is intended for Ubuntu 22.04 with ROS 2 Humble.' >&2
  exit 1
fi
apt-get update
apt-get install -y --no-install-recommends \
  ros-humble-librealsense2 \
  ros-humble-realsense2-camera \
  ros-humble-realsense2-camera-msgs \
  ros-humble-realsense2-description \
  ros-humble-rqt-image-view \
  ros-humble-image-view \
  ros-humble-pointcloud-to-laserscan \
  v4l-utils
# The ROS SDK package includes the viewer/tools but not system udev rules.
# Use the upstream SDK rules supplied with this installer; avoid duplicates.
existing_rules=()
shopt -s nullglob
existing_rules=(/etc/udev/rules.d/*realsense*.rules /usr/lib/udev/rules.d/*realsense*.rules)
if [[ ${#existing_rules[@]} -eq 0 ]]; then
  install -m 0644 "${setup_directory}/99-realsense-libusb.rules" \
    /etc/udev/rules.d/99-realsense-libusb.rules
else
  echo "Existing RealSense udev rules retained: ${existing_rules[*]}"
fi
udevadm control --reload-rules
# Apply to this camera only rather than restarting unrelated USB devices.
udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor=8086 --attr-match=idProduct=0b5c
udevadm settle
echo 'RealSense packages installed. Reconnect the D455 before the hardware test.'

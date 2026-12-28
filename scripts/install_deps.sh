#!/usr/bin/env bash
# Dependency installer for CAC 2027 rover_ws (Ubuntu 24.04/Jazzy or 22.04/Humble)
set -euo pipefail

ROS_DISTRO="${ROS_DISTRO:-}"
if [[ -z "${ROS_DISTRO}" ]]; then
  if [[ -d /opt/ros/jazzy ]]; then
    ROS_DISTRO="jazzy"
  elif [[ -d /opt/ros/humble ]]; then
    ROS_DISTRO="humble"
  else
    echo "ERROR: No ROS 2 installation found under /opt/ros (expected jazzy or humble)."
    exit 1
  fi
fi

echo "==> Installing CAC 2027 rover_ws dependencies for ROS 2 ${ROS_DISTRO}..."

sudo apt-get update
sudo apt-get install -y \
  "ros-${ROS_DISTRO}-rmw-cyclonedds-cpp" \
  "ros-${ROS_DISTRO}-robot-state-publisher" \
  "ros-${ROS_DISTRO}-joint-state-publisher" \
  "ros-${ROS_DISTRO}-joint-state-publisher-gui" \
  "ros-${ROS_DISTRO}-xacro" \
  "ros-${ROS_DISTRO}-tf2-ros" \
  "ros-${ROS_DISTRO}-tf2-geometry-msgs" \
  "ros-${ROS_DISTRO}-robot-localization" \
  "ros-${ROS_DISTRO}-rtabmap-ros" \
  "ros-${ROS_DISTRO}-navigation2" \
  "ros-${ROS_DISTRO}-nav2-bringup" \
  "ros-${ROS_DISTRO}-nav2-simple-commander" \
  "ros-${ROS_DISTRO}-nav2-smac-planner" \
  "ros-${ROS_DISTRO}-nav2-mppi-controller" \
  "ros-${ROS_DISTRO}-nav2-regulated-pure-pursuit-controller" \
  "ros-${ROS_DISTRO}-apriltag-ros" \
  "ros-${ROS_DISTRO}-apriltag-msgs" \
  "ros-${ROS_DISTRO}-image-transport" \
  "ros-${ROS_DISTRO}-image-transport-plugins" \
  "ros-${ROS_DISTRO}-compressed-image-transport" \
  "ros-${ROS_DISTRO}-topic-tools" \
  "ros-${ROS_DISTRO}-cv-bridge" \
  "ros-${ROS_DISTRO}-rviz2" \
  "ros-${ROS_DISTRO}-rqt-tf-tree" \
  "ros-${ROS_DISTRO}-joy" \
  joystick \
  libgflags-dev \
  nlohmann-json3-dev \
  libgoogle-glog-dev \
  libusb-1.0-0-dev \
  libeigen3-dev \
  python3-numpy \
  python3-vcstool \
  python3-colcon-common-extensions \
  python3-rosdep

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
echo "==> Importing OrbbecSDK_ROS2 (main branch for Gemini E) into ${WS_DIR}/src..."
if [[ ! -d "${WS_DIR}/src/OrbbecSDK_ROS2" ]]; then
  vcs import "${WS_DIR}/src" < "${WS_DIR}/rover_ws.repos"
else
  echo "    OrbbecSDK_ROS2 already present, skipping clone."
fi

echo "==> Installing Orbbec udev rules (required to open Gemini E without sudo)..."
UDEV_SCRIPT="${WS_DIR}/src/OrbbecSDK_ROS2/orbbec_camera/scripts/install_udev_rules.sh"
if [[ -f "${UDEV_SCRIPT}" ]]; then
  sudo bash "${UDEV_SCRIPT}"
  sudo udevadm control --reload-rules && sudo udevadm trigger
  echo "    udev rules installed. Unplug and reconnect the Orbbec Gemini E."
else
  echo "    WARNING: udev script not found at ${UDEV_SCRIPT}"
fi

echo "==> Running rosdep..."
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init || true
fi
rosdep update
rosdep install --from-paths "${WS_DIR}/src" --ignore-src -r -y

echo "==> Done! Build with:"
echo "    cd ${WS_DIR}"
echo "    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
echo "    export CYCLONEDDS_URI=file://${WS_DIR}/config/cyclonedds.xml"
echo "    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"

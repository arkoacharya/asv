#!/usr/bin/env bash
# Install ROS 2 Jazzy (ros-base + build tools + Cyclone DDS) on Ubuntu 24.04, x86_64 or arm64
# (Jetson). Safe to re-run. Follows docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html.
#   ./scripts/install_ros2_jazzy.sh            # ros-base (Jetson)
#   ./scripts/install_ros2_jazzy.sh desktop    # ros-desktop with RViz (laptop)
set -euo pipefail
VARIANT=${1:-ros-base}

. /etc/os-release
if [[ "$VERSION_CODENAME" != "noble" ]]; then
  echo "This script targets Ubuntu 24.04 (noble); found $VERSION_CODENAME." >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y software-properties-common curl locales
sudo add-apt-repository -y universe
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi

sudo apt-get update
sudo apt-get install -y "ros-jazzy-${VARIANT}" ros-dev-tools ros-jazzy-rmw-cyclonedds-cpp

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update

LINE='source /opt/ros/jazzy/setup.bash'
grep -qxF "$LINE" ~/.bashrc || echo "$LINE" >> ~/.bashrc
LINE='export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
grep -qxF "$LINE" ~/.bashrc || echo "$LINE" >> ~/.bashrc

echo "ROS 2 Jazzy installed. Open a new terminal (or 'source ~/.bashrc')."
echo "Then once: sudo ./scripts/setup_dds_host.sh   (Cyclone buffers for full-size camera frames, D-021)"

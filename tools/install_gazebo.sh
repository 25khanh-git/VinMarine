#!/bin/bash
# One-time install: Gazebo Harmonic + what ardupilot_gazebo needs to build.
# Run in your own terminal:  sudo bash ~/ros2_ws/src/tools/install_gazebo.sh
set -e

if [ "$(id -u)" -ne 0 ]; then
  echo "Please run with sudo: sudo bash $0"
  exit 1
fi

apt-get update
apt-get install -y curl lsb-release gnupg

# Gazebo (OSRF) apt repository
curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  > /etc/apt/sources.list.d/gazebo-stable.list
apt-get update

# Gazebo Harmonic (matches ROS 2 Jazzy) + ROS bridge for later (camera topics)
apt-get install -y gz-harmonic ros-jazzy-ros-gz

# ardupilot_gazebo plugin build dependencies
apt-get install -y libgz-sim8-dev rapidjson-dev cmake build-essential \
  libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav gstreamer1.0-gl

echo
echo "Done. Check with:  gz sim --versions"

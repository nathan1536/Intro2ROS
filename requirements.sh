#!/bin/bash

# Check and install system utility if missing.
if ! command -v lsb_release &> /dev/null; then
  echo "Installing lsb-release..."
  sudo apt update && sudo apt install -y lsb-release
fi

if ! command -v curl &> /dev/null; then
  echo "Installing curl..."
  sudo apt update && sudo apt install -y curl
fi

if ! dpkg -s gnupg &> /dev/null; then
  echo "Installing gnupg..."
  sudo apt update && sudo apt install -y gnupg
fi

# Install python3-catkin-tools only if missing.
if ! command -v catkin &> /dev/null; then
  echo "Installing python3-catkin-tools..."
  sudo apt update && sudo apt-get install -y python3-catkin-tools
fi

# Check and install ROS if not detected.
if ! command -v rosversion &> /dev/null; then
  echo "ROS not detected. Installing full version of ROS Noetic..."
  sudo rm -f /etc/apt/sources.list.d/ros-noetic.list
  sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-noetic.list'
  curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
  sudo apt update && sudo apt install -y ros-noetic-desktop-full

  if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    echo "Initializing rosdep..."
    sudo apt install -y python3-rosdep
    sudo rosdep init
    rosdep update
  fi
fi

# Source ROS if available and proceed only if ROS was installed.
if [ -f /opt/ros/noetic/setup.bash ]; then
  source /opt/ros/noetic/setup.bash
else
  echo "ROS setup.bash not found. Exiting."
  exit 1
fi

# Update ROS dependencies.
sudo apt update
sudo apt-key del F42ED6FBAB17C654 || true
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update
sudo apt install -y \
  ros-noetic-octomap-rviz-plugins \
  ros-noetic-octomap-server \
  ros-noetic-move-base \
  ros-noetic-costmap-2d \
  ros-noetic-global-planner \
  ros-noetic-teb-local-planner

# Check and install Python dependencies only if pip is available.
if ! command -v pip3 &> /dev/null; then
  echo "Installing python3-pip..."
  sudo apt update && sudo apt install -y python3-pip
fi
sudo apt install -y python3-empy python3-dev build-essential

# Upgrade Python packages ensuring required versions.
pip3 install --upgrade torch torchvision numpy opencv-python matplotlib pillow ultralytics

# Run rosdep install if needed.
rosdep install --from-paths src --ignore-src -r -y

echo "Requirements installed!"
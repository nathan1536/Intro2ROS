#!/bin/bash

echo "Starting autonomous driving simulation setup..."

# Step into the workspace directory
cd "$(dirname "$0")"

# Install dependencies
if [ -x "./requirements.sh" ]; then
    echo "Installing dependencies..."
    ./requirements.sh
else
    echo "requirements.sh not found or not executable!"
    exit 1
fi

# Source ROS
source /opt/ros/noetic/setup.bash

# Build the workspace
echo "Building workspace..."
catkin build
if [ $? -ne 0 ]; then
    echo "Catkin build failed, exiting."
    exit 1
fi

# Source workspace
source devel/setup.bash

# Launch simulation
echo "Launching simulation..."
roslaunch launch/main.launch
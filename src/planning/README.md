# Planning Module

A ROS Noetic package for path and trajectory planning of the autonomous vehicle. Uses global_planner for path planning and teb_local_planner for trajectory planning. For more information, please refer to our project documentation.

## Table of Contents

- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Building](#building)
- [Running](#running)
- [Real-time Parameter Tuning](#real-time-parameter-tuning)

## Prerequisites

- Ubuntu 20.04 (Focal)
- ROS Noetic
- A workspace initialized with `catkin_make` or `catkin_tools`

## Installation

1. **Refresh ROS GPG key** (if you encounter `EXPKEYSIG` errors):

    ```bash
    sudo apt-key del F42ED6FBAB17C654
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
    sudo apt update
    ```

2. **Install ROS dependencies**:

    ```bash
    sudo apt update
    sudo apt install \
      ros-noetic-octomap-rviz-plugins \
      ros-noetic-octomap-server \
      ros-noetic-move-base \
      ros-noetic-costmap-2d \
      ros-noetic-global-planner \
      ros-noetic-teb-local-planner
    ```

### Set to executable ###

```bash
cd ./src/planning/scripts
chmod +x path_planner_node.py
chmod +x traj_planner_node.py
```

### Test planning in simulation ###

```bash
roslaunch planning simulation+planning.launch
````

### Real-time parameter tuning (after running the launch file) ###

```bash
rosrun rqt_reconfigure rqt_reconfigure
```
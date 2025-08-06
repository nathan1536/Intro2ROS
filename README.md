# Autonomous Driving Simulator – Team 21

This is our Teams' repository for the group project **Autonomous Driving** for the "Introduction to ROS" course. This file will provide you with the information needed to run our project. 

---
## ROS GRAPH
![ROS GRAPH](doc/ROSNODETOPIC.png)

## Completed Tasks

- [x] Successfully working perception pipeline 
- [x] Successfully working path planning 
- [x] Successfully working trajectory planning 
- [x] Successfully avoiding other cars
- [x] Successfully stopping/driving at street lights
- [x] Time to complete the mission ~570s

### Bonus Task
- [x] Solving the problem **without using a semantic camera** using YOLOv8


## System Requirements
- **Operating System**: Ubuntu 20.04 (either natively installed or via Windows Subsystem for Linux - WSL)
- **ROS Version**: ROS Noetic

## Getting Started
### 1. Clone the repository 
```bash
git clone <https://gitlab.lrz.de/ge43lej/ros_team_21.git>
cd ros_team_21
```
### 2. Build and run the simulation
```bash
./run_all.sh
```
This script will automatically: 
- Install all ROS dependencies
- Build the workspace 
- Launch the Unity simulation
- Start RViz with all necessary visualizations
- Start the full ROS node stack

---

## What you will see
After launching the system you should see:
- A Unity environment running the simulated ego vehicle
- In RViz:
  - A green line representing the global path
  - A small red line showing the current trajectory
  - Red arrows indicating the target waypoints
- An occupancy map being built in real-time as the car navigates

### Demo Video
Watch the system in action: [Simulatio Demo Video](https://drive.google.com/file/d/10qinyxSwoFzlK0cY54DU-f8IdgXrlnmS/view?usp=drive_link)

---

### Work Distribution
![Work Distribuion](doc/Distribution.png)


## Notes
- This project is developed on **Ubuntu 20.04.6** with **ROS noetic**
- Compatibility with other ROS versions or Ubuntu distributions is **not** guaranteed.
- A native Ubuntu installation will significantly improve performance over virtual machines.


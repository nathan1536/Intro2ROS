#!/usr/bin/env bash
# record_traffic_lights.sh
set -e

mkdir -p ~/traffic_light_bags

IMAGE_TOPIC=/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw

rosrun topic_tools throttle messages "$IMAGE_TOPIC" 2 /rgb_left_throttled &
THROTTLE_PID=$!

rosbag record -O ~/traffic_light_bags/traffic_lights.bag -l 1000 /rgb_left_throttled

kill $THROTTLE_PID

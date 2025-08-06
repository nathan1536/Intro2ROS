#!/usr/bin/env python3
import os

import cv2
import rosbag
from cv_bridge import CvBridge
from tqdm import tqdm

"""
    Extract images from a ROS bag file containing traffic light images.
    The images are saved in a specified output directory with filenames based on their timestamps.
"""
BAG_PATH = os.path.expanduser("~/traffic_light_bags/traffic_lights.bag")
OUT_DIR = os.path.expanduser("~/traffic_light_dataset")
IMAGE_TOPIC = "/rgb_left_throttled"

os.makedirs(OUT_DIR, exist_ok=True)
bridge = CvBridge()

with rosbag.Bag(BAG_PATH, "r") as bag:
    msg_count = bag.get_message_count(topic_filters=[IMAGE_TOPIC])

    for _, msg, t in tqdm(
            bag.read_messages(topics=[IMAGE_TOPIC]),
            total=msg_count,
            desc="Extracting frames"):
        cv_img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        filename = f"{OUT_DIR}/frame_{t.to_nsec()}.jpg"
        cv2.imwrite(filename, cv_img)

print(f"Extracted {msg_count} images to {OUT_DIR}")

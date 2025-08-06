#!/usr/bin/env python3
import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


class TrafficLightIdentifier:
    """
    A ROS node to identify traffic light semantic IDs in images from a semantic camera.
    It visualizes the semantic IDs with unique colors and allows interaction via mouse clicks.
    The node subscribes to the semantic camera topic and displays the colored semantic image.
    Semantic Camera is not currently used in this project; this class is intended for future integration with semantic camera data.
    """

    def __init__(self):
        self.bridge = CvBridge()
        self.colored_image = None
        self.semantic_image = None

        # Create window and set mouse callback
        cv2.namedWindow("Semantic Image (Colored)")
        cv2.setMouseCallback("Semantic Image (Colored)", self.mouse_callback)

        # Subscribe to semantic camera
        rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw",
                         Image, self.image_callback)

        while not rospy.is_shutdown():
            if self.colored_image is not None:
                cv2.imshow("Semantic Image (Colored)", self.colored_image)
            key = cv2.waitKey(1)
            if key == 27:  # ESC key
                break

    def image_callback(self, msg):
        try:
            # Try with a specific encoding instead of passthrough
            self.semantic_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")

            # Create a colored visualization
            h, w = self.semantic_image.shape
            colored = np.zeros((h, w, 3), dtype=np.uint8)

            # Log all unique IDs in the image
            unique_ids = np.unique(self.semantic_image)
            rospy.loginfo(f"Found semantic IDs: {unique_ids}")

            # Use different colors for different IDs
            for id_val in unique_ids:
                mask = (self.semantic_image == id_val)
                # Generate unique color based on ID that's visibly different
                r = (id_val * 13) % 256
                g = (id_val * 27) % 256
                b = (id_val * 41) % 256
                colored[mask] = [b, g, r]  # BGR format for OpenCV

                # Log pixel counts for important IDs
                count = np.sum(mask)
                percent = (count * 100.0) / (h * w)
                if 0.01 < percent < 5:
                    rospy.loginfo(f"Class ID {id_val}: {count} pixels ({percent:.2f}%)")

            self.colored_image = colored

        except Exception as e:
            rospy.logerr(f"Error processing image: {e}")

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self.semantic_image is not None:
            id_val = self.semantic_image[y, x]
            rospy.loginfo(f"Clicked point ({x},{y}) has semantic ID: {id_val}")

            # Create a mask just for this ID
            mask = (self.semantic_image == id_val).astype(np.uint8) * 255
            cv2.imshow(f"Mask for ID {id_val}", mask)


if __name__ == "__main__":
    rospy.init_node('traffic_light_identifier')
    TrafficLightIdentifier()

# 76 car 215 light

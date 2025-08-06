#!/usr/bin/env python3
import numpy as np
import rospy
from cv_bridge import CvBridge
from msgs.msg import TrafficLightState
from sensor_msgs.msg import Image
from ultralytics import YOLO


class TrafficLightDetector:
    """
    A ROS node that detects traffic lights using YOLOv8 from images
    received from two cameras (left and right).
    It publishes the detected traffic light state to a topic.
    The node also subscribes to a depth image topic to estimate the distance
    to the detected traffic lights.
    The traffic light states are published as a custom message type TrafficLightState.

    The commented-out sections for publishing annotated images can be enabled, which will
    publish images with bounding boxes and labels drawn around detected traffic lights.
    You can uncomment those lines to visualize the detections in RViz or other tools.

    The class uses a YOLOv8 model for detection, which is loaded from a specified
    model path parameter.
    """

    def __init__(self):
        rospy.init_node('traffic_light_detector', anonymous=True)

        # Load YOLOv8 model
        model_path = rospy.get_param('~traffic_light_model_path',
                                     'src/perception/models/traffic_lights/traffic_light_detector.pt')
        self.model = YOLO(model_path)

        # Initialize CV Bridge
        self.bridge = CvBridge()

        # Camera topics
        self.depth_image = None

        left_camera_topic = rospy.get_param('~left_camera_topic',
                                            '/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw')
        right_camera_topic = rospy.get_param('~right_camera_topic',
                                             '/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw')
        depth_topic = rospy.get_param('~depth_image_topic',
                                      '/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw')

        # Set up subscribers and publisher
        self.left_image_sub = rospy.Subscriber(left_camera_topic, Image,
                                               lambda msg: self.image_callback(msg, "left"))
        self.right_image_sub = rospy.Subscriber(right_camera_topic, Image,
                                                lambda msg: self.image_callback(msg, "right"))
        self.depth_sub = rospy.Subscriber(depth_topic, Image, self.depth_callback)

        self.tl_pub = rospy.Publisher('/perception/traffic_light', TrafficLightState, queue_size=10)

        # self.left_annotated_pub = rospy.Publisher('/perception/traffic_light/left_annotated', Image, queue_size=1)
        # self.right_annotated_pub = rospy.Publisher('/perception/traffic_light/right_annotated', Image, queue_size=1)

        # Class mapping from YOLO to message enum values
        self.class_to_state = {
            0: TrafficLightState.RED,
            1: TrafficLightState.YELLOW,
            2: TrafficLightState.GREEN,
        }

        # Keep track of recent detections for filtering
        self.recent_detections = {"left": None, "right": None}
        self.confidence_threshold = 0.5

    def image_callback(self, msg, camera):
        try:
            # Convert ROS Image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            annotated_image = cv_image.copy()

            # Run YOLOv8 inference
            results = self.model(cv_image, verbose=False)

            best_detection = None
            best_confidence = self.confidence_threshold

            # Process results
            for result in results:
                boxes = result.boxes
                for box in boxes:
                    # Get class and confidence
                    cls_id = int(box.cls.item())
                    confidence = float(box.conf.item())

                    # Skip low confidence detections
                    if confidence < self.confidence_threshold:
                        continue

                    # Update the best detection if confidence is higher
                    if confidence > best_confidence:
                        # Get traffic light state
                        state = self.class_to_state.get(cls_id, TrafficLightState.UNKNOWN)

                        # Get bounding box coordinates
                        x1, y1, x2, y2 = box.xyxy[0].tolist()
                        x, y = int((x1 + x2) / 2), int((y1 + y2) / 2)  # center point
                        width = int(x2 - x1)
                        height = int(y2 - y1)

                        if self.depth_image is not None:
                            # Estimate distance using depth image
                            h, w = self.depth_image.shape
                            if 0 <= y < h and 0 <= x < w:
                                window_size = 5
                                half = window_size // 2
                                x_start = max(0, x - half)
                                x_end = min(w, x + half + 1)
                                y_start = max(0, y - half)
                                y_end = min(h, y + half + 1)

                                depth_roi = self.depth_image[y_start:y_end, x_start:x_end]
                                valid_depths = depth_roi[(depth_roi > 0) & np.isfinite(depth_roi)]

                                if valid_depths.size > 0:
                                    distance = np.median(valid_depths) / 1000.0
                                else:
                                    distance = -1.0
                            else:
                                rospy.logwarn(f"Pixel ({x},{y}) out of depth bounds {self.depth_image.shape}")
                                distance = -1.0
                        else:
                            rospy.logwarn("Depth image not yet received.")
                            distance = -1.0

                        # x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                        # state_name = {
                        #     TrafficLightState.RED: "RED",
                        #     TrafficLightState.YELLOW: "YELLOW",
                        #     TrafficLightState.GREEN: "GREEN",
                        #     TrafficLightState.UNKNOWN: "UNKNOWN"
                        # }[state]
                        #
                        # # Draw box and label (choose color based on traffic light state)
                        # color = {
                        #     TrafficLightState.RED: (0, 0, 255),  # Red
                        #     TrafficLightState.YELLOW: (0, 255, 255),  # Yellow
                        #     TrafficLightState.GREEN: (0, 255, 0),  # Green
                        #     TrafficLightState.UNKNOWN: (255, 255, 255)  # White
                        # }[state]
                        #
                        # # Draw rectangle and text
                        # cv2.rectangle(annotated_image, (x1, y1), (x2, y2), color, 2)
                        # label = f"{state_name}: {confidence:.2f}, Distance: {distance:.2f}"
                        # cv2.putText(annotated_image, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

                        best_detection = {
                            "state": state,
                            "confidence": confidence,
                            "x": x,
                            "y": y,
                            "width": width,
                            "height": height,
                            "header": msg.header,
                            "distance": distance
                        }

                        # print(best_detection)

                        best_confidence = confidence

            # Store this camera's best detection
            self.recent_detections[camera] = best_detection

            # Publish the best detection from either camera
            self.publish_best_detection()

            # Publish annotated image
            annotated_msg = self.bridge.cv2_to_imgmsg(annotated_image, "bgr8")
            annotated_msg.header = msg.header
            # if camera == "left":
            #     self.left_annotated_pub.publish(annotated_msg)
            # else:
            #     self.right_annotated_pub.publish(annotated_msg)

        except Exception as e:
            rospy.logerr(f"Error processing image from {camera} camera: {str(e)}")

    def depth_callback(self, msg):
        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as e:
            rospy.logerr(f"Error converting depth image: {e}")

    def publish_best_detection(self):
        # Find the best detection from both cameras
        best_detection = None
        best_confidence = self.confidence_threshold

        for camera in ["left", "right"]:
            detection = self.recent_detections[camera]
            if detection and detection["confidence"] > best_confidence:
                best_detection = detection
                best_confidence = detection["confidence"]

        # If we found a good detection, publish it
        if best_detection:
            tl_msg = TrafficLightState()
            tl_msg.header = best_detection["header"]
            tl_msg.state = best_detection["state"]
            tl_msg.confidence = best_detection["confidence"]
            tl_msg.x = best_detection["x"]
            tl_msg.y = best_detection["y"]
            tl_msg.width = best_detection["width"]
            tl_msg.height = best_detection["height"]
            tl_msg.distance = best_detection["distance"]

            self.tl_pub.publish(tl_msg)

            state_names = {
                TrafficLightState.RED: "RED",
                TrafficLightState.YELLOW: "YELLOW",
                TrafficLightState.GREEN: "GREEN",
                TrafficLightState.UNKNOWN: "UNKNOWN"
            }
            rospy.loginfo(
                f"Detected {state_names[best_detection['state']]} traffic light with confidence {best_detection['confidence']:.2f}")


if __name__ == '__main__':
    try:
        detector = TrafficLightDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

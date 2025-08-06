# Perception Module

This module handles all perception-related functionality for the autonomous vehicle system.

## Coordinate Frame Build-up:

### Components:

- `sensor_tf_broadcaster.py`: Publishes the coordinate frames for various camera in the ROS system.

### Frames

- `world`: The global coordinate frame.
- `OurCar/INS`: The inertial navigation system frame of the vehicle.
- `OurCar/Sensors/DepthCamera`: The depth camera frame, which provides depth information.
- `OurCar/Sensors/LeftRGBCamera`: The left RGB camera frame, which captures color images.
- `OurCar/Sensors/RightRGBCamera`: The right RGB camera frame, which captures color images.
- `OurCar/Sensors/SemanticCamera`: The semantic camera frame, which provides semantic segmentation data.

## Usage:

```bash
# Run the sensor TF broadcaster to publish coordinate frames
rosrun perception sensor_tf_broadcaster.py
```

## Traffic Light Detection

The traffic light detection system uses a YOLOv8 model for traffic light detection and classification.

It processes images from the vehicle's cameras to identify traffic lights and their states (red, yellow, green). The
detected traffic lights are then published as ROS messages for further processing by other modules.

The traffic light state message in the package ROS msgs include the position of the traffic lights in the image, their
state, confidence scores, and the distance to the car, which can be used for decision-making in navigation and control
systems.

### Components:

- `traffic_light_detector.py`: Main detector node using YOLOv8 model
- `data`: Directory containing sample images for testing
- `models/traffic_lights/traffic_light_detector.pt`: Trained YOLOv8 model weights
- `utils`: Utility scripts for image processing and data handling

### Helper Scripts inside `utils`:

- `record_traffic_lights.sh`: Script to record traffic light images from the left camera
    - Usage: `./record_traffic_lights.sh` in the terminal under the `src/perception` directory.
    - This script uses the `rosbag` command to record images from the left camera topic for a specified duration.
    - It saves the recorded images in a directory named `data/traffic_lights`.
- `extract_images.py`: Extracts images from a ROS bag file for testing purposes.
    - Usage: `python3 extract_images.py`
- `split_train_val.py`: Splits a dataset into training, validation and test sets
- `semaintic_id_finder.py`: Finds semantic IDs of semantic camera for traffic lights in images[not used]

### Preparation for Training of YOLOv8 Model:

1. Collect images of traffic lights with the help of `record_traffic_lights.sh` script.
2. Extract images from a ROS bag using `extract_images.py`.
3. Split the dataset into training and validation sets using `split_train_val.py`.
4. Annotate the images using a tool like LabelImg or CVAT to create bounding boxes around traffic lights and label them
   with their states (red, yellow, green).
    - Save annotations in YOLO Detection format (text files with the same name as images).
5. Train the YOLOv8 model using the collected images and annotations and then save the best model weights in the
   `models/traffic_lights` directory.
6. The training process is not done in this module rather separately with google colab, you can download the zip
   file contains images and labels for training under data/traffic_lights. The training parameters are listed under
   usage.

### Current traffic light detection model performance:

**Model Information:**

- Ultralytics 8.3.167 🚀 Python-3.11.13 torch-2.6.0+cu124
- CUDA:0 (Tesla T4, 15095MiB)
- Model summary (fused): 72 layers, 11,126,745 parameters, 0 gradients, 28.4 GFLOPs

**Performance Metrics:**

| Class  | Images | Instances | Precision | Recall | mAP50 | mAP50-95 |
|--------|--------|-----------|-----------|--------|-------|----------|
| All    | 168    | 201       | 0.985     | 0.987  | 0.987 | 0.622    |
| RED    | 91     | 121       | 1.000     | 0.980  | 0.995 | 0.632    |
| YELLOW | 18     | 25        | 0.958     | 1.000  | 0.972 | 0.618    |
| GREEN  | 37     | 55        | 0.997     | 0.982  | 0.994 | 0.617    |

### Usage:

```bash
# Make sure you have YOLOv8 installed, if not, install it using pip:
pip install ultralytics

# Train the YOLOv8 model, assuming a dataset ready in the `data` directory
yolo detect train \
  model=yolov8s.pt \
  data=data/data.yaml \
  epochs=100 \
  imgsz=640 \
  hsv_h=0.015 hsv_s=0.7 hsv_v=0.4 \
  translate=0.1 scale=0.5 \
  mosaic=1.0 mixup=0.2 fliplr=0.5
  


# Run the traffic light detector
rosrun perception traffic_light_detector.py

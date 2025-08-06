#!/usr/bin/env python3
import math

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from tf.transformations import quaternion_from_euler, quaternion_multiply


class SensorTfBroadcaster:
    """
    A ROS node to broadcast the transforms of various sensors relative to the INS frame.
    This node reads parameters for the world frame, INS frame, and sensor frames,
    and publishes the transforms at a fixed rate.
    The sensors include depth camera, RGB cameras (left and right), and semantic camera.
    The transforms are fixed offsets relative to the INS frame, with a pre-computed quaternion
    for the sensor mount orientation (-90° about Z, then X).
    """

    def __init__(self):
        rospy.init_node("sensor_tf_broadcaster")

        # Read parameters for sensor frames and INS frame
        self.world_frame = rospy.get_param('~world_frame', 'world')
        self.ins_frame = rospy.get_param('~ins_frame', 'OurCar/INS')
        self.depth_frame = rospy.get_param('~depth_camera_frame', 'OurCar/Sensors/DepthCamera')
        self.rgb_left_frame = rospy.get_param('~rgb_camera_left_frame', 'OurCar/Sensors/LeftRGBCamera')
        self.rgb_right_frame = rospy.get_param('~rgb_camera_right_frame', 'OurCar/Sensors/RightRGBCamera')
        self.semantic_frame = rospy.get_param('~semantic_camera_frame', 'OurCar/Sensors/SemanticCamera')

        # Log the frames being used
        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.tf_buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf_buffer)

        # Pre-compute the sensor-mount quaternion (-90 ° about Z, then X)
        qz = quaternion_from_euler(0, 0, -math.pi / 2)
        qx = quaternion_from_euler(-math.pi / 2, 0, 0)
        self.sensor_q = quaternion_multiply(qz, qx)

        # Fixed offsets (relative INS) for each sensor; tweak if they move
        self.mounts = {
            self.depth_frame: (0.82, 0.00, 0.56),
            self.semantic_frame: (0.82, 0.00, 0.56),
            self.rgb_left_frame: (0.82, -0.20, 0.56),
            self.rgb_right_frame: (0.82, 0.20, 0.56)
        }

        self.spin()

    def spin(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            try:
                # Make sure the INS pose is available; timeout after 0.2 s
                self.tf_buffer.lookup_transform(self.world_frame, self.ins_frame,
                                                rospy.Time(0),
                                                rospy.Duration(0.2))
                # Publish the sensor frames relative to the INS frame
                self.publish_sensor_frames()
            except (tf2_ros.LookupException,
                    tf2_ros.ExtrapolationException) as e:
                rospy.logwarn_throttle(5.0, f"Waiting for {self.world_frame}→INS: {e}")
            rate.sleep()

    def publish_sensor_frames(self):
        now = rospy.Time.now()
        tf_msgs = []

        for child, (x, y, z) in self.mounts.items():
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.ins_frame  # parent: INS
            t.child_frame_id = child  # child: sensor

            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = z
            t.transform.rotation.x, \
                t.transform.rotation.y, \
                t.transform.rotation.z, \
                t.transform.rotation.w = self.sensor_q

            tf_msgs.append(t)

        self.broadcaster.sendTransform(tf_msgs)


if __name__ == "__main__":
    try:
        SensorTfBroadcaster()
    except rospy.ROSInterruptException:
        pass

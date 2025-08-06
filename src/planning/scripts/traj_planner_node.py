#!/usr/bin/env python3
import rospy, tf
from nav_msgs.msg import Path, Odometry
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint
from geometry_msgs.msg import Transform, Twist, Point, PoseStamped
from teb_local_planner.msg import FeedbackMsg, TrajectoryMsg
# import customized message types of trajectory for our controller
from msgs.msg import Trajectory, TrajectoryArray

class TrajPlannerNode:
    """
    A ROS node that subscribes to the car's pose and twist, publishes odometry for planner,
    and converts the trajectory output of the TEB planner to a custom trajectory message type and publishes it for the controller.

    For more information, please refer to our project documentation.
    """

    def __init__(self):
        rospy.loginfo("Initializing Trajectory Planner Node...")
        rospy.init_node('traj_planner_node')

        self.current_pose = None
        self.current_twist = None
        self.global_path = None

        # obtain vehicle pose and twist from simulation
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.cb_pose)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/Twist', Twist, self.cb_twist)
        rospy.Subscriber('/move_base/NavfnROS/plan', Path, self.cb_global)
        rospy.loginfo("Subscribed to Unity car pose and twist topics.")

        # Odometry publisher
        self.odom_pub = rospy.Publisher('/Unity_ROS_message_Rx/OurCar/CoM/odom', Odometry, queue_size=1)
        # use timer to produce and publish odometry at a fixed rate
        self.timer = rospy.Timer(rospy.Duration(0.02), self.pub_odom)

        # subscribe feedback message containing planned traj from TEB planner, and extract the traj
        rospy.Subscriber('/move_base/TebLocalPlannerROS/teb_feedback', FeedbackMsg, self.cb_teb_feedback)
        # publish converted traj for controller
        # self.traj_pub = rospy.Publisher('/traj_planner/planned_trajectory', TrajectoryMsg, queue_size=1)  # uncomment this line to convert the traj output of TEB planner to TrajectoryMsg (standard from teb package)
        self.traj_pub = rospy.Publisher('/traj_planner/planned_trajectory', TrajectoryArray, queue_size=1)  # use this line to convert the traj output of TEB planner to TrajectoryArray (customized message type for our controller)

    def cb_pose(self, msg):
        self.current_pose = msg.pose

    def cb_twist(self, msg):
        self.current_twist = msg

    def cb_global(self, msg):
        self.global_path = msg
    
    def pub_odom(self, event):  # combine pose and twist as Odometry and publish
        if not self.current_pose or not self.current_twist:
            return  # make sure we have both the latest pose and twist
        
        rospy.loginfo("Current Pose: %s, Current Twist: %s", self.current_pose, self.current_twist)

        odom = Odometry()
        odom.header.stamp = rospy.Time.now()
        odom.header.frame_id = "world"  # world frame
        odom.child_frame_id = "OurCar/INS"  # vehicle chassis frame
        # Fill in the pose part
        odom.pose.pose = self.current_pose
        odom.pose.covariance = [0.0]*36 
        # Fill in the twist part
        odom.twist.twist = self.current_twist
        odom.twist.covariance = [0.0]*36

        self.odom_pub.publish(odom)

    def cb_teb_feedback(self, fb: FeedbackMsg): # extract the planned trajectory (to our customized message type) from feedback message and publish it

        # original traj output of TEB planner in TrajectoryMsg (standard from teb package)
        # containing more information e.g. orientation, angular velocity, time, etc.
        selected_traj = fb.trajectories[fb.selected_trajectory_idx]

        # convert the traj output of TEB planner to TrajectoryArray (customized message type for our controller)
        # containing only x, y, v
        traj = TrajectoryArray()

        for point in selected_traj.trajectory:
            traj_point = Trajectory()
            traj_point.x = point.pose.position.x
            traj_point.y = point.pose.position.y

            # obtain yaw from quaternion orientation
            _, _, traj_point.yaw = tf.transformations.euler_from_quaternion([point.pose.orientation.x, point.pose.orientation.y, point.pose.orientation.z, point.pose.orientation.w])  

            traj_point.v = point.velocity.linear.x
            traj.targetpoints.append(traj_point)
        
        # self.traj_pub.publish(selected_traj)  # uncomment this line to directly publish the TrajectoryMsg (standard from teb package)
        self.traj_pub.publish(traj)  # uncomment this line to publish the converted TrajectoryArray (customized message type for our controller)

if __name__ == "__main__":
    try:
        traj_planner = TrajPlannerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.logerr("Trajectory planner node interrupted.")

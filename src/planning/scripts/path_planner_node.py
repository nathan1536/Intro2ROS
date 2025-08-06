#!/usr/bin/env python3
import rospy, actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from geometry_msgs.msg import Point, Quaternion, PoseStamped
from tf.transformations import quaternion_from_euler
from visualization_msgs.msg import Marker, MarkerArray


class PathPlannerNode:
    """
    A ROS node that plans a path using preset waypoints and sends current waypoint as goal to the move_base action server.
    It visualizes the waypoints in RViz and updates the current waypoint based on the car's position.
    If all waypoints are reached, it stops sending goals and logs the total time taken.

    For more information, please refer to our project documentation.
    """

    def __init__(self):

        rospy.loginfo("Initializing Path Planner Node...")
        rospy.init_node('path_planner_node')

        self.start_time = None
        self.reached_destination = False

        # Load preset waypoints and start index from parameters and publish them for visualization in RViz
        rospy.loginfo("Loading waypoints...")
        self.waypoints = rospy.get_param('~waypoints', [])
        self.idx = rospy.get_param('~start_index', 0)
        self.pub_waypoints = rospy.Publisher('path_planner/waypoints', MarkerArray, queue_size=1, latch=True)
        self.visualize_waypoints()
        rospy.loginfo(self.waypoints)
        rospy.loginfo("Loaded %d waypoints, starting from index %d", len(self.waypoints), self.idx)

        # Initialize action client for move_base
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo("Waiting for move_base server...")
        self.client.wait_for_server()
        rospy.loginfo("Connected to move_base server")
        # Subscribe to the global planner's planned path topic and send goals to move_base 
        rospy.Subscriber('/move_base/GlobalPlanner/plan', Path, self.cb_plan)
        self.pub_path = rospy.Publisher('path_planner/planned_path', Path, queue_size=1)
        rospy.sleep(1)  # Allow time for subscribers to connect
        self.send_next_waypoint()
        # Subscribe to the car's position to update waypoints
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.update_waypoint)
    
    def cb_plan(self, msg):
        # rospy.loginfo("Received planned path to waypoint %d with %d poses", self.idx, len(msg.poses))
        self.pub_path.publish(msg)
    
    def update_waypoint(self, msg):
        if self.idx == rospy.get_param('~start_index', 0) and self.start_time is None:
            self.start_time = rospy.Time.now()
            rospy.loginfo("Starting navigation, recording start time: %s", self.start_time)

        if self.idx >= len(self.waypoints):
            if not self.reached_destination:
                rospy.loginfo("All waypoints reached, stopping.")
                self.client.cancel_all_goals()
                end_time = rospy.Time.now()
                duration = (end_time - self.start_time).to_sec()
                rospy.loginfo("Navigation completed! Total time: %.2f seconds", duration)
                self.reached_destination = True
            return

        # check if the car has reached the current waypoint, if so, send the next waypoint
        current_waypoint = self.waypoints[self.idx]
        car_position = msg.pose.position
        distance = ((car_position.x - current_waypoint['x']) ** 2 + (car_position.y - current_waypoint['y']) ** 2) ** 0.5
        
        if distance < 1.5:  # Threshold distance to consider the waypoint reached
            rospy.loginfo("Waypoint %d reached", self.idx)
            self.idx += 1
            self.send_next_waypoint()
        
    def send_next_waypoint(self):
        if self.idx >= len(self.waypoints):
            rospy.loginfo("All waypoints reached, stopping.")
            self.client.cancel_all_goals()
            return
        
        waypoint = self.waypoints[self.idx]
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "world"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = waypoint['x']
        goal.target_pose.pose.position.y = waypoint['y']
        q = quaternion_from_euler(0, 0, waypoint['yaw'])
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]

        rospy.loginfo("Sending waypoint %d: %s", self.idx, str(goal.target_pose.pose))
        
        self.client.send_goal(goal, done_cb=self.goal_done_callback)
    
    def goal_done_callback(self, state, result):
        if state == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo("Reached waypoint %d", self.idx)
            self.idx += 1
            self.send_next_waypoint()
        else:
            rospy.logwarn("Failed to reach waypoint %d, state: %s", self.idx, str(state))
    
    def visualize_waypoints(self):
        marker_array = MarkerArray()

        for i, wp in enumerate(self.waypoints):
    
            # Arrow Marker (indicating position and orientation)  
            arrow_marker = Marker()
            arrow_marker.header.frame_id = "world"  # Set coordinate frame to map
            arrow_marker.header.stamp = rospy.Time.now()
            arrow_marker.ns = "waypoints"
            arrow_marker.id = i  # Unique ID
            arrow_marker.type = Marker.ARROW
            arrow_marker.action = Marker.ADD
            
            # set the position and orientation of the arrow
            arrow_marker.pose.position = Point(wp['x'], wp['y'], 0)
            q = quaternion_from_euler(0, 0, wp['yaw'])  # Only Z-axis rotation (yaw)
            arrow_marker.pose.orientation = Quaternion(*q)
            rospy.loginfo("Visualizing waypoint %d at (%f, %f) with yaw %f", i, wp['x'], wp['y'], wp['yaw'])

            # Arrow size and color
            arrow_marker.scale.x = 5  # Arrow length
            arrow_marker.scale.y = 1  # Arrow width
            arrow_marker.scale.z = 1  # Arrow height (less impact for ARROW type)
            arrow_marker.color.r = 1.0  # Red component
            arrow_marker.color.g = 0.0  # Green component (set to green for distinction)
            arrow_marker.color.b = 0.0
            arrow_marker.color.a = 1.0  # Transparency
            
            marker_array.markers.append(arrow_marker)

            # optional: add numbered text labels    
            text_marker = Marker()
            text_marker.header = arrow_marker.header
            text_marker.ns = "labels"
            text_marker.id = i + 1000  # Avoid conflict with arrow ID
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.pose.position = Point(wp['x'], wp['y'], 3)  # Text height offset
            text_marker.text = str(i)  # Display number
            text_marker.scale.z = 2  # Font size
            text_marker.color.r = 1.0  # Red component
            text_marker.color.g = 0.0
            text_marker.color.b = 0.0
            text_marker.color.a = 1.0
            marker_array.markers.append(text_marker)

        self.pub_waypoints.publish(marker_array)

if __name__ == '__main__':
    try:
        path_planner = PathPlannerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.logerr("Path planner node interrupted.")
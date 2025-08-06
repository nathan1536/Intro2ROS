#!/usr/bin/env python3
import rospy
from msgs.msg import TrafficLightState, BehaviorCommand
from std_msgs.msg import Header


class DecisionNode:
    def __init__(self):
        rospy.init_node('decision_making', anonymous=True)
        self.behavior_pub = rospy.Publisher('/behavior_cmd', BehaviorCommand, queue_size=10)
        rospy.Subscriber('/perception/traffic_light', TrafficLightState, self._tl_callback)
        # track last message time and start timeout timer
        self.last_msg_time = rospy.Time.now()
        rospy.Timer(rospy.Duration(1.0), self._check_timeout)
        rospy.loginfo('decision_making node started')

    def _tl_callback(self, msg):
        self.last_msg_time = rospy.Time.now()
        cmd = BehaviorCommand()
        cmd.header = msg.header
        if msg.state == TrafficLightState.RED and msg.distance <= 34.0:
            cmd.command = BehaviorCommand.STOP
        else:
            cmd.command = BehaviorCommand.CRUISE
        self.behavior_pub.publish(cmd)
        action = 'STOP' if cmd.command == BehaviorCommand.STOP else 'CRUISE'
        rospy.loginfo(action)

    def _check_timeout(self, event):
        if (rospy.Time.now() - self.last_msg_time).to_sec() > 1.0:
            cmd = BehaviorCommand()
            # create a header timestamped now
            cmd.header = Header(stamp=rospy.Time.now())
            cmd.command = BehaviorCommand.CRUISE
            self.behavior_pub.publish(cmd)
            rospy.loginfo('CRUISE (timeout)')


if __name__ == '__main__':
    try:
        DecisionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

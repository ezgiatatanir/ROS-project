#!/usr/bin/env python3
import rospy
import tf
from nav_msgs.msg import Odometry

def handle_robot_tf(odom_msg, robot_name):
    br = tf.TransformBroadcaster()
    position = odom_msg.pose.pose.position
    orientation = odom_msg.pose.pose.orientation
    br.sendTransform(
        (position.x, position.y, 0),
        (orientation.x, orientation.y, orientation.z, orientation.w),
        rospy.Time.now(),
        f"{robot_name}/base_link",
        "world"
    )

if __name__ == '__main__':
    rospy.init_node('robot_tf_broadcaster')

    rospy.Subscriber('/tb3_0/odom', Odometry, handle_robot_tf, "tb3_0")
    rospy.Subscriber('/tb3_1/odom', Odometry, handle_robot_tf, "tb3_1")
    rospy.Subscriber('/tb3_2/odom', Odometry, handle_robot_tf, "tb3_2")

    rospy.spin()


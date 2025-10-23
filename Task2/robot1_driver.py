#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist

def move():
    rospy.init_node('robot1_driver')
    pub = rospy.Publisher('/tb3_0/cmd_vel', Twist, queue_size=1)
    rate = rospy.Rate(10)

    move_cmd = Twist()
    move_cmd.linear.x = 0.2
    move_cmd.angular.z = 0.2

    while not rospy.is_shutdown():
        pub.publish(move_cmd)
        rate.sleep()

if __name__ == '__main__':
    move()


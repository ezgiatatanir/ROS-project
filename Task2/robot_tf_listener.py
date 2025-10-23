#!/usr/bin/env python3
import rospy
import tf
import math
from geometry_msgs.msg import Twist

if __name__ == '__main__':
    rospy.init_node('robot_tf_listener')

    listener = tf.TransformListener()

    pub_tb3_1 = rospy.Publisher('/tb3_1/cmd_vel', Twist, queue_size=1)
    pub_tb3_2 = rospy.Publisher('/tb3_2/cmd_vel', Twist, queue_size=1)

    # GÜVENLİ TAKİP MESAFESİ (metre cinsinden)
    SAFE_DISTANCE = 0.8

    rate = rospy.Rate(10.0)
    while not rospy.is_shutdown():
        try:
            (trans_1, rot_1) = listener.lookupTransform('/tb3_1/base_link', '/tb3_0/base_link', rospy.Time(0))
            (trans_2, rot_2) = listener.lookupTransform('/tb3_2/base_link', '/tb3_1/base_link', rospy.Time(0))
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            rate.sleep()
            continue

        # --- tb3_1 için kontrol ---
        distance_1 = math.sqrt(trans_1[0]**2 + trans_1[1]**2)
        vel_msg_1 = Twist()
        
        if distance_1 > SAFE_DISTANCE:
            vel_msg_1.linear.x = 0.5 * distance_1
            vel_msg_1.angular.z = 4.0 * math.atan2(trans_1[1], trans_1[0])
        else:
            # Çok yaklaşıldıysa, sadece dön, ileri gitme.
            vel_msg_1.linear.x = 0.0
            vel_msg_1.angular.z = 4.0 * math.atan2(trans_1[1], trans_1[0])
            
        pub_tb3_1.publish(vel_msg_1)

        # --- tb3_2 için kontrol ---
        distance_2 = math.sqrt(trans_2[0]**2 + trans_2[1]**2)
        vel_msg_2 = Twist()

        if distance_2 > SAFE_DISTANCE:
            vel_msg_2.linear.x = 0.5 * distance_2
            vel_msg_2.angular.z = 4.0 * math.atan2(trans_2[1], trans_2[0])
        else:
            vel_msg_2.linear.x = 0.0
            vel_msg_2.angular.z = 4.0 * math.atan2(trans_2[1], trans_2[0])

        pub_tb3_2.publish(vel_msg_2)

        rate.sleep()

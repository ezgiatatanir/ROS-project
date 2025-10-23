#!/usr/bin/env python3

import rospy
import random
from yasar_final_project.srv import DetermineSettings, DetermineSettingsResponse
from yasar_final_project.msg import RobotMsg
from geometry_msgs.msg import Twist

def handle_determine_settings(req):
    """
    Servis isteğini işleyen fonksiyon.
    Robot ID'sine göre hızları ayarlar ve rastgele bir ödül sayısı üretir.
    """
    rospy.loginfo(f"Settings request received for robot_id: {req.robotId} with award_limit: {req.awardLimit}")

    response = DetermineSettingsResponse()
    robot_msg = RobotMsg()
    speed = Twist()

    # Robot ID'ye göre hızları ata
    if req.robotId == 1:
        speed.linear.x = 0.2
        speed.angular.z = 0.2
    elif req.robotId == 2:
        speed.linear.x = 0.3
        speed.angular.z = 0.3
    else:
        rospy.logwarn(f"Unknown robot_id: {req.robotId}. Using default speeds.")
        speed.linear.x = 0.1
        speed.angular.z = 0.1
    
    # awardLimit'e göre rastgele bir ödül sayısı üret
    try:
        num_awards = random.randint(1, req.awardLimit)
    except ValueError:
        rospy.logerr("awardLimit must be at least 1. Setting num_awards to 1.")
        num_awards = 1

    robot_msg.speed = speed
    robot_msg.num_awards = num_awards
    
    response.NavigationSetting = robot_msg
    
    rospy.loginfo(f"Settings for robot_id {req.robotId}: Speed(lin={speed.linear.x}, ang={speed.angular.z}), NumAwards={num_awards}")
    
    return response

def settings_server():
    """
    ROS düğümünü başlatır ve servisi oluşturur.
    """
    rospy.init_node('settings_server_node')
    s = rospy.Service('determine_settings', DetermineSettings, handle_determine_settings)
    rospy.loginfo("DetermineSettings service is ready.")
    rospy.spin()

if __name__ == "__main__":
    try:
        settings_server()
    except rospy.ROSInterruptException:
        pass

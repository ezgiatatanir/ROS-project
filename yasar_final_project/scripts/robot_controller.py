#!/usr/bin/env python3

import rospy
import random
import math
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf.transformations import euler_from_quaternion
# Make sure your package name in the next two lines is correct
from yasar_final_project.srv import DetermineSettings
from yasar_final_project.msg import AwardLocations

class RobotController:
    def __init__(self):
        rospy.init_node('robot_controller', anonymous=True)

        # Parametreleri al (launch dosyasından gelecek)
        self.robot_name = rospy.get_param('~robot_name')
        self.robot_id = rospy.get_param('~robot_id')
        self.other_robot_name = rospy.get_param('~other_robot_name')
        self.award_limit = rospy.get_param('~award_limit')
        
        # YAML dosyasından R parametresini al
        self.R = rospy.get_param('/R')
        
        # Yayıncılar ve Aboneler
        self.cmd_vel_pub = rospy.Publisher(f'/{self.robot_name}/cmd_vel', Twist, queue_size=10)
        self.award_pub = rospy.Publisher(f'/{self.robot_name}/award_locations', AwardLocations, queue_size=1, latch=True)

        rospy.Subscriber(f'/{self.robot_name}/base_scan', LaserScan, self.laser_callback)
        rospy.Subscriber(f'/{self.robot_name}/base_pose_ground_truth', Odometry, self.odom_callback)
        rospy.Subscriber(f'/{self.other_robot_name}/award_locations', AwardLocations, self.other_award_callback)

        # Durum makinesi ve değişkenler
        self.state = 'INITIALIZING'
        self.pose = None
        self.laser_data = None
        self.yaw = 0.0
        
        # Hareket kontrolü için değişkenler
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        self.num_awards = 0
        self.turn_direction = -1 if self.robot_id == 1 else 1 # Robot 1 starts by turning left, Robot 2 by turning right
        self.side_move_start_pos = None
        self.target_yaw = 0.0
        
        # Robot 2 için hedef belirleme
        self.other_robot_initial_pos = None
        self.got_other_initial_pos = False
        if self.robot_id == 2:
            rospy.loginfo(f"Robot 2 is subscribing to {self.other_robot_name}'s odometry.")
            self.other_robot_odom_sub = rospy.Subscriber(f'/{self.other_robot_name}/base_pose_ground_truth', Odometry, self.other_robot_odom_callback)

        # Ödül ve Hücre Bilgileri
        self.cell_coords = self.generate_cell_coords()
        self.award_locations = []
        self.chosen_award_ids = []
        ### NEW ###: Define target cell ID for each robot
        self.target_cell_id = 0
        if self.robot_id == 1:
            self.target_cell_id = 24
        elif self.robot_id == 2:
            self.target_cell_id = 10
        rospy.loginfo(f"[{self.robot_name}] My target cell is ID: {self.target_cell_id}")

        rospy.loginfo(f"Controller for {self.robot_name} (ID: {self.robot_id}) initialized.")
        ### NEW ###: Function to snap the current angle to the nearest cardinal direction
    def get_closest_cardinal_angle(self, angle_rad):
        """
        Snaps a given angle in radians to the nearest cardinal direction
        (0, pi/2, pi, -pi/2).
        """
        cardinal_angles = [0, math.pi / 2, math.pi, -math.pi / 2]
        
        # Adjust for the wrap-around at pi / -pi
        # We check both pi and -pi for the 'West' direction.
        angles_to_check = [0, math.pi / 2, math.pi, -math.pi, -math.pi / 2]
        
        closest_angle = 0
        min_diff = float('inf')

        for cardinal in angles_to_check:
            diff = abs(self.normalize_angle(angle_rad - cardinal))
            if diff < min_diff:
                min_diff = diff
                closest_angle = cardinal
        
        # Return pi instead of -pi for consistency if that's the closest
        if closest_angle == -math.pi:
            return math.pi
            
        return closest_angle
        
    def other_robot_odom_callback(self, msg):
        """Sadece Robot 2 için: Robot 1'in ilk pozisyonunu yakalar."""
        if not self.got_other_initial_pos:
            self.other_robot_initial_pos = msg.pose.pose.position
            self.got_other_initial_pos = True
            rospy.loginfo(f"[{self.robot_name}] Received {self.other_robot_name}'s initial position: ({self.other_robot_initial_pos.x:.2f}, {self.other_robot_initial_pos.y:.2f})")
            self.other_robot_odom_sub.unregister() # Bir daha dinlemeye gerek yok

    def other_award_callback(self, msg):
        """Diğer robottan gelen ödül konumlarını yazdırır."""
        rospy.loginfo(f"--- [{self.robot_name}] received award locations from [{self.other_robot_name}] ---")
        for i, point in enumerate(msg.locations):
            rospy.loginfo(f"Award {i+1}: x={point.x:.2f}, y={point.y:.2f}")
        rospy.loginfo("----------------------------------------------------")

    def laser_callback(self, msg):
        self.laser_data = msg

    def odom_callback(self, msg):
        self.pose = msg.pose.pose
        orientation_q = self.pose.orientation
        _, _, self.yaw = euler_from_quaternion([orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])

    ### NEW ###: Function to find the current cell ID based on position
    def get_current_cell_id(self):
        """Calculates the closest cell ID to the robot's current position."""
        if not self.pose:
            return None
        
        min_dist_sq = float('inf')
        current_id = None
        robot_pos = self.pose.position
        
        for cell_id, cell_center in self.cell_coords.items():
            dist_sq = (robot_pos.x - cell_center.x)**2 + (robot_pos.y - cell_center.y)**2
            if dist_sq < min_dist_sq:
                min_dist_sq = dist_sq
                current_id = cell_id
        
        # Only return the ID if we are reasonably close to the center
        if math.sqrt(min_dist_sq) < 2.0: # Cell width/2 is 1.5, so 2.0 is a safe threshold
            return current_id
        return None

    def call_settings_service(self):
        """Ayarları almak için servisi çağırır."""
        service_name = '/determine_settings'
        rospy.loginfo(f"[{self.robot_name}] Waiting for service {service_name}...")
        rospy.wait_for_service(service_name)
        try:
            determine_settings = rospy.ServiceProxy(service_name, DetermineSettings)
            response = determine_settings(self.robot_id, self.award_limit)
            
            self.linear_vel = response.NavigationSetting.speed.linear.x
            self.angular_vel = response.NavigationSetting.speed.angular.z
            self.num_awards = response.NavigationSetting.num_awards
            
            rospy.loginfo(f"[{self.robot_name}] Received settings: linear_vel={self.linear_vel}, angular_vel={self.angular_vel}, num_awards={self.num_awards}")
            self.determine_award_locations()
            return True
        except rospy.ServiceException as e:
            rospy.logerr(f"[{self.robot_name}] Service call failed: {e}")
            return False

    def generate_cell_coords(self):
        """Grid'deki hücrelerin merkez koordinatlarını oluşturur."""
        coords = {}
        # Grid 6x6, her hücre 3.16x3.16, toplam boyut 19x19
        # Harita boyutu 19x19, merkez (0,0)
        # x_start = -19/2 + 19/12 = -7.91
        # y_start = -19/2 + 19/12 = -7.91
        # step = 19/6 = 3.16
        step = 19.0 / 6.0
        start = -19.0 / 2.0 + step / 2.0
        xs = [start + i * step for i in range(6)]
        ys = [start + i * step for i in range(6)]
        cell_id = 1
        # The map IDs go from bottom-left, row by row.
        for y in ys:
            for x in xs:
                coords[cell_id] = Point(x=x, y=y, z=0)
                cell_id += 1
        return coords
    
    def determine_award_locations(self):
        """Rastgele ödül konumlarını seçer."""
        if self.num_awards > 0:
            all_cell_ids = list(self.cell_coords.keys())
            chosen_ids = random.sample(all_cell_ids, self.num_awards)
            self.award_locations = [self.cell_coords[id] for id in chosen_ids]
            rospy.loginfo(f"[{self.robot_name}] Will place {self.num_awards} awards at cell IDs: {chosen_ids}")

    def stop_robot(self):
        self.cmd_vel_pub.publish(Twist())

    def normalize_angle(self, angle):
        """Açıyı -pi ile pi arasına normalleştirir."""
        return (angle + math.pi) % (2 * math.pi) - math.pi

    def run(self):
        rate = rospy.Rate(10) # 10 Hz
        
        last_cell_id = -1

        while not rospy.is_shutdown():
            if not self.pose or not self.laser_data:
                rate.sleep()
                continue

            ### MODIFIED ###: Check for task completion based on cell ID at every loop
            # This check runs as long as the robot is in its primary motion phase.
            if self.state not in ['COMPLETED', 'MOVING_TO_GOAL', 'DONE', 'INITIALIZING']:
                current_cell = self.get_current_cell_id()
                
                # Log current cell when it changes
                if current_cell is not None and current_cell != last_cell_id:
                    rospy.loginfo(f"[{self.robot_name}] Entered cell {current_cell}")
                    last_cell_id = current_cell

                # Check for completion
                if current_cell is not None and current_cell == self.target_cell_id:
                    rospy.loginfo(f"[{self.robot_name}] Reached target cell {current_cell}. Stopping pattern.")
                    self.stop_robot()
                    self.state = 'COMPLETED'
                    # Continue to the next loop iteration to process the new 'COMPLETED' state
                    continue
            
            # --- STATE MACHINE ---
            if self.state == 'INITIALIZING':
                rospy.loginfo(f"[{self.robot_name}] is initializing and calling settings service...")
                if self.call_settings_service():
                    # Wait for Robot 2 to get Robot 1's position
                    if self.robot_id == 2:
                        while not self.got_other_initial_pos and not rospy.is_shutdown():
                            rospy.loginfo_throttle(2, f"[{self.robot_name}] Waiting for {self.other_robot_name}'s initial position...")
                            rate.sleep()
                    self.state = 'MOVING_UP'
                else:
                    rospy.logerr("Failed to get settings. Shutting down.")
                    rospy.signal_shutdown("Service call failed")
            
            elif self.state == 'MOVING_UP' or self.state == 'MOVING_DOWN':
                ### ROBUST LASER HANDLING ###
                # First, ensure we have valid laser data to prevent crashes
                if not self.laser_data or not self.laser_data.ranges:
                    rospy.logwarn_throttle(1, f"[{self.robot_name}] No laser data ranges, stopping.")
                    self.stop_robot()
                    rate.sleep()
                    continue # Skip this loop iteration

                # Calculate the indices for the front-facing arc dynamically
                num_ranges = len(self.laser_data.ranges)
                center_index = num_ranges // 2
                
                # Check a 60-degree arc in front of the robot (30 degrees each side)
                # This assumes approx 1 degree per index, which is common.
                arc_width_indices = 30 
                start_index = max(0, center_index - arc_width_indices)
                end_index = min(num_ranges, center_index + arc_width_indices)

                front_arc_ranges = self.laser_data.ranges[start_index:end_index]

                # Filter out 'inf' or 'nan' values to be safe before calling min()
                valid_ranges = [r for r in front_arc_ranges if math.isfinite(r)]

                if not valid_ranges:
                    rospy.logwarn_throttle(1, f"[{self.robot_name}] All front laser readings are invalid, stopping.")
                    self.stop_robot()
                    rate.sleep()
                    continue # Skip this loop iteration

                # Now it's safe to find the minimum distance
                front_dist = min(valid_ranges)
                
                if front_dist > 0.8:
                    move_cmd = Twist()
                    move_cmd.linear.x = self.linear_vel
                    self.cmd_vel_pub.publish(move_cmd)
                else:
                    self.stop_robot()
                    self.state = 'TURNING'
                    # Turn left/right depending on the robot's pre-set direction
                    base_angle = self.get_closest_cardinal_angle(self.yaw)
                    self.target_yaw = self.normalize_angle(base_angle + self.turn_direction * math.pi / 2)
                    rospy.loginfo(f"[{self.robot_name}] Wall detected. Turning to {math.degrees(self.target_yaw):.1f} degrees.")

            elif self.state == 'TURNING':
                angle_diff = self.normalize_angle(self.target_yaw - self.yaw)
                if abs(angle_diff) > 0.02: # ~3 degree tolerance
                    move_cmd = Twist()
                    # Use a fixed but reasonable angular velocity for turning
                    move_cmd.angular.z = self.angular_vel * (1 if angle_diff > 0 else -1)
                    self.cmd_vel_pub.publish(move_cmd)
                else:
                    self.stop_robot()
                    rospy.sleep(0.2) 
                    # If we were moving sideways, now we move up/down
                    if self.side_move_start_pos: 
                        self.side_move_start_pos = None
                        # Decide to move up or down based on which way we are facing
                        # Facing ~PI/2 is UP, facing ~-PI/2 is DOWN
                        if abs(self.normalize_angle(self.yaw - math.pi/2)) < 0.2:
                             self.state = 'MOVING_UP'
                        else:
                             self.state = 'MOVING_DOWN'
                        self.turn_direction *= -1 # Reverse turn direction for next time
                    else: # If we were moving up/down, now we move sideways
                        self.state = 'MOVING_SIDEWAYS'
                        self.side_move_start_pos = self.pose.position
                    rospy.loginfo(f"[{self.robot_name}] Turn complete. New state: {self.state}")

            elif self.state == 'MOVING_SIDEWAYS':
                dist_moved = math.sqrt((self.pose.position.x - self.side_move_start_pos.x)**2 + 
                                       (self.pose.position.y - self.side_move_start_pos.y)**2)
                if dist_moved < self.R:
                    move_cmd = Twist()
                    move_cmd.linear.x = self.linear_vel
                    self.cmd_vel_pub.publish(move_cmd)
                else:
                    self.stop_robot()
                    self.state = 'TURNING'
                    # Turn to face up/down
                    base_angle = self.get_closest_cardinal_angle(self.yaw)
                    self.target_yaw = self.normalize_angle(base_angle + self.turn_direction * math.pi / 2)
                    rospy.loginfo(f"[{self.robot_name}] Moved sideways. Turning to {math.degrees(self.target_yaw):.1f} degrees.")

            elif self.state == 'COMPLETED':
                rospy.loginfo(f"[{self.robot_name}] has completed its pattern.")
                award_msg = AwardLocations()
                award_msg.locations = self.award_locations
                self.award_pub.publish(award_msg)
                rospy.loginfo(f"[{self.robot_name}] published award locations.")
                if not self.chosen_award_ids:
                    rospy.loginfo("  (No awards to publish)")
                else:
                    # zip() fonksiyonu ile ID ve konumu aynı anda alıyoruz
                    for cell_id, point in zip(self.chosen_award_ids, self.award_locations):
                        rospy.loginfo(f"  - Cell ID: {cell_id:<3} -> Position (x: {point.x:6.2f}, y: {point.y:6.2f})")
                rospy.loginfo("---------------------------------------------------")
                

                
                if self.robot_id == 2:
                    if self.got_other_initial_pos:
                        self.state = 'MOVING_TO_GOAL'
                        rospy.loginfo("Robot 2 is now moving to Robot 1's initial position.")
                    else:
                        rospy.logerr("Robot 2 FAILED to get Robot 1's position. Cannot move to goal.")
                        self.state = 'DONE'
                else:
                    self.state = 'DONE'

            elif self.state == 'MOVING_TO_GOAL': # Sadece Robot 2 için
                goal = self.other_robot_initial_pos
                dx = goal.x - self.pose.position.x
                dy = goal.y - self.pose.position.y
                distance_to_goal = math.sqrt(dx**2 + dy**2)

                if distance_to_goal < 0.2:
                    self.stop_robot()
                    self.state = 'DONE'
                    rospy.loginfo("Robot 2 has reached the goal (Robot 1's start).")
                else:
                    angle_to_goal = math.atan2(dy, dx)
                    angle_diff = self.normalize_angle(angle_to_goal - self.yaw)
                    
                    move_cmd = Twist()
                    if abs(angle_diff) > 0.1:
                        move_cmd.angular.z = self.angular_vel * (1 if angle_diff > 0 else -1)
                    else:
                        move_cmd.linear.x = min(self.linear_vel, distance_to_goal) # Slow down near goal
                    self.cmd_vel_pub.publish(move_cmd)

            elif self.state == 'DONE':
                rospy.loginfo(f"[{self.robot_name}] is done.")
                # Keep node alive to receive messages from other robot
                rospy.spin()
                
            rate.sleep()

if __name__ == '__main__':
    try:
        controller = RobotController()
        controller.run()
    except rospy.ROSInterruptException:
        pass

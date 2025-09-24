#! /usr/bin/env python

import rospy
from my_rb1_ros.srv import Rotate, RotateResponse
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_from_euler, euler_from_quaternion
import math as m

class Rotation: 
    
    def __init__(self):
        self.move_rotation = Twist()
        self.rate = rospy.Rate(50)
        self.current_angular_velocity = 0.0
        self.target_angular_velocity = 0.5
        self.alpha = 0.005
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.sub = rospy.Subscriber('/odom', Odometry, self.odom_callback)
        self.ser = rospy.Service('/rotate_robot', Rotate , self.service_callback) # create the Service called rotate_robot with the defined callback

    def service_callback(self, request):
        rospy.loginfo("Service rotate_robot Requested")
        self.rotation_degrees = request.degrees
        self.rotation_angle = m.radians(self.rotation_degrees)
        
        self.rotation()

        rospy.loginfo("Service rotate_robot Completed")
        response = RotateResponse()
        response.success = True
        return response # the service Response class, in this case EmptyResponse
    
    def odom_callback(self, msg): 
        self.pose = msg.pose.pose

        # self.current_position = [self.pose.position.x, self.pose.position.y]

        self.quaternion = self.pose.orientation

        self.orientation_list = [self.quaternion.x, self.quaternion.y, self.quaternion.z, self.quaternion.w]
        (roll, pitch, yaw) = euler_from_quaternion(self.orientation_list)

        self.current_orientation_yaw = yaw# current robot orientation in radians
    
    def rotation(self): 
        self.move_rotation.linear.x = 0

        # Considering the switching when crossing the ends of the range
        self.turning_dirc_angle = self.current_orientation_yaw + self.rotation_angle
        if self.turning_dirc_angle < -m.pi: 
            self.turning_dirc_angle = 2 * m.pi + self.turning_dirc_angle
        elif self.turning_dirc_angle > m.pi: 
            self.turning_dirc_angle = self.turning_dirc_angle - 2 * m.pi
        else: 
            pass
        
        if self.rotation_angle > 0: 
            if self.rotation_angle <= m.pi: 
                self.set_angular_velocity = self.target_angular_velocity
                rospy.loginfo("Turn left")
            else: 
                self.set_angular_velocity = -self.target_angular_velocity
                rospy.loginfo("Turn right")
        elif self.rotation_angle < 0: 
            if self.rotation_angle >= -m.pi: 
                self.set_angular_velocity = -self.target_angular_velocity
                rospy.loginfo("Turn right")
            else: 
                self.set_angular_velocity = self.target_angular_velocity
                rospy.loginfo("Turn left")
    
        # When the direction is not correct
        while not rospy.is_shutdown():
            self.current_angle_diff = self.current_orientation_yaw - self.turning_dirc_angle
            if abs(self.current_angle_diff) > m.pi: 
                self.current_angle_diff = 2*m.pi - abs(self.current_angle_diff)
            rospy.loginfo(f"Current: {self.current_orientation_yaw} and distance: {self.current_angle_diff}")
            
            if abs(self.current_angle_diff) < 0.3 * abs(self.rotation_angle): 
                self.set_angular_velocity = 0
                self.alpha = 0.0083

            if abs(self.current_angle_diff) < 5e-3: 
                rospy.loginfo("Target direction reached")
                self.move_rotation.angular.z = 0
                self.current_angular_velocity = 0.0
                self.alpha = 0.005
                self.pub.publish(self.move_rotation)
                self.rate.sleep()
                self.rotation_angle = 0
                break
            
            self.smooth_velocity = self.low_pass_filter()
            self.current_angular_velocity = self.smooth_velocity
            self.move_rotation.angular.z = self.smooth_velocity
            self.pub.publish(self.move_rotation)
            self.rate.sleep()
        
    def low_pass_filter(self):
        return self.alpha * self.set_angular_velocity + (1 - self.alpha) * self.current_angular_velocity
    
    """
    def path_planning(self): 
        # Generate vertices to move to
        self.target_points = [[self.current_position[0] + self.displacement, self.current_position[1]], \
                        [self.current_position[0] + self.displacement, self.current_position[1] + self.displacement], \
                        [self.current_position[0], self.current_position[1] + self.displacement], \
                        [self.current_position[0], self.current_position[1]]]

    def turning(self): 
        rospy.loginfo(f"The next target point is: {self.target_points[self.j]}")

        # Calculate the turing direction angle
        self.next_target_point = self.target_points[self.j]

        turning_dirc_vector = [self.next_target_point[0] - self.current_position[0], \
                            self.next_target_point[1] - self.current_position[1]]
        
        # The direction the robot is supposed to turn to
        self.turning_dirc_angle = m.acos(turning_dirc_vector[0]/m.sqrt(turning_dirc_vector[0]**2 + turning_dirc_vector[1]**2))
        if turning_dirc_vector[1] < 0: 
            self.turning_dirc_angle = -self.turning_dirc_angle
        rospy.loginfo(f"The angle the robot needs to turn to this time is: {self.turning_dirc_angle}")

        # A comparison to see which side to choose is the faster
        self.angle_diff = self.turning_dirc_angle - self.current_orientation_yaw # difference between target angle and current angle in radians
        rospy.loginfo(f"The angle difference this time is: {self.angle_diff}")

        self.move_square.linear.x = 0

        if self.angle_diff > 0: 
            if self.angle_diff <= m.pi: 
                self.move_square.angular.z = -0.5
                rospy.loginfo("Turn left")
            else: 
                self.move_square.angular.z = 0.5
                rospy.loginfo("Turn right")
        elif self.angle_diff < 0: 
            if self.angle_diff >= -m.pi: 
                self.move_square.angular.z = 0.5
                rospy.loginfo("Turn right")
            else: 
                self.move_square.angular.z = -0.5
                rospy.loginfo("Turn left")

        # When the direction is not correct
        while not rospy.is_shutdown():
            self.current_angle_diff = self.current_orientation_yaw - self.turning_dirc_angle
            rospy.loginfo(f"Current: {self.current_orientation_yaw} and distance: {self.current_angle_diff}")
            # rospy.spin()
            if abs(self.current_angle_diff) < 5e-2: 
                rospy.loginfo("Target direction reached")
                break
            
            self.pub.publish(self.move_square)
            self.rate.sleep()
    
    def marching(self): 
        while not rospy.is_shutdown(): 
            self.current_distance = m.sqrt(abs( (self.next_target_point[0] - self.pose.position.x)**2 - \
                                      (self.next_target_point[1] - self.pose.position.y)**2 ))
            rospy.loginfo(f"The current distance to the target point is: {self.current_distance}")
            
            if self.current_distance < 5e-2: 
                rospy.loginfo("Target point reached")
                break
            
            self.move_square.linear.x = 0.5
            self.move_square.angular.z = 0
            self.pub.publish(self.move_square)
            self.rate.sleep()
    
    def moving(self): 
        i = 0
        flag = len(self.target_points)
        while i < self.repetitions: 
            for self.j in range(flag): 
                self.turning()
                self.marching()
            i = i + 1

    def halt(self): 
        self.move_square.linear.x = 0
        self.pub.publish(self.move_square)
        self.rate.sleep()
    """

if __name__ == '__main__': 
    rospy.init_node('service_rotate_robot_server')
    Rotation()
    rospy.loginfo("Service /rotate_robot Ready")
    rospy.spin() # mantain the service open.
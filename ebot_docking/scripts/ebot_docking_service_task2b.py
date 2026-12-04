#!/usr/bin/env python3

## Overview

# ###
# This ROS2 script is designed to control a robot's docking behavior with a rack. 
# It utilizes odometry data, ultrasonic sensor readings, and provides docking control through a custom service. 
# The script handles both linear and angular motion to achieve docking alignment and execution.
# ###

# Import necessary ROS2 packages and message types
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf_transformations import euler_from_quaternion
from ebot_docking.srv import DockSw  # Import custom service message
import math, statistics

# Define a class for your ROS2 node
class MyRobotDockingController(Node):

    def __init__(self):
        # Initialize the ROS2 node with a unique name
        super().__init__('my_robot_docking_controller')

        # Create a callback group for managing callbacks
        self.callback_group = ReentrantCallbackGroup()

        # Subscribe to odometry data for robot pose information
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odometry_callback, 10)

        # Subscribe to ultrasonic sensor data for distance measurements
        self.ultrasonic_rl_sub = self.create_subscription(Range, '/ultrasonic_rl/scan', self.ultrasonic_rl_callback, 10)
        # Add another one here
        self.ultrasonic_rr_sub = self.create_subscription(Range, '/ultrasonic_rr/scan', self.ultrasonic_rr_callback, 10)

        # Create a ROS2 service for controlling docking behavior, can add another custom service message
        self.dock_control_srv = self.create_service(DockSw, 'dock_control', self.dock_control_callback, callback_group=self.callback_group)

        # Create a publisher for sending velocity commands to the robot
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        # Initialize all  flags and parameters here
        
        self.is_docking = False
        self.target_distance = None
        self.target_orientation = None
        self.current_x = 0.0
        self.current_y = 0.0
        self.robot_pose = [0.0, 0.0, 0.0]
        self.usrleft_value = None
        self.usrright_value = None
        self.dock_aligned = False
        self.ultrasonic_angle = 0.0

        # Initialize a timer for the main control loop
        self.controller_timer = self.create_timer(0.05, self.controller_loop)

    # Callback function for odometry data
    def odometry_callback(self, msg):
        # Extract and update robot pose information from odometry message
        self.robot_pose[0] = msg.pose.pose.position.x
        self.robot_pose[1] = msg.pose.pose.position.y
        quaternion_array = msg.pose.pose.orientation
        orientation_list = [quaternion_array.x, quaternion_array.y, quaternion_array.z, quaternion_array.w]
        _, _, yaw = euler_from_quaternion(orientation_list)
        self.robot_pose[2] = yaw

    def quaternion_to_euler(self, q):
        # Convert quaternion to Euler angles
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return 0.0, 0.0, yaw

    # Callback function for the left ultrasonic sensor
    def ultrasonic_rl_callback(self, msg):
        self.usrleft_value = msg.range

    # Callback function for the right ultrasonic sensor
    def ultrasonic_rr_callback(self, msg):
        self.usrright_value = msg.range
    #

    # Utility function to normalize angles within the range of -π to π (OPTIONAL)
    def normalize_angle(self, angle):
        
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def get_current_distance(self):
    # Calculate Euclidean distance to the target position
        return math.sqrt((self.robot_pose[0] - self.target_distance)**2 + (self.robot_pose[1] - 0.0)**2)


    # Main control loop for managing docking behavior

    def controller_loop(self):

        # The controller loop manages the robot's linear and angular motion 
        # control to achieve docking alignment and execution
        if self.is_docking:
            current_distance = self.get_current_distance()
            print("curr dist" ,current_distance)
            if current_distance is None:
                return
            
            # Angular correction based on orientation error
            angle_error = self.normalize_angle(self.target_orientation - self.robot_pose[2])
            
            # distance_error = self.target_distance - current_distance
            usr = self.usrright_value
            usl = self.usrleft_value
            distance_error = ((usr + usl) / 2)
            # print("dist error" ,distance_error)
            angular_velocity = (1 * angle_error) if abs(angle_error) > 0.05 else 0.0
            
            linear_velocity = 0.0

            print('Ultra sound sensor output: ', usr, usl)
            # If orientation is aligned (angle error is small), proceed to linear movement
            if abs(angle_error) <= 0.05:
                
            # Step 2: Correct distance after alignment
                # current_distance = self.get_current_distance()
                # distance_error = self.target_distance - current_distance
                linear_velocity = -(1 * distance_error) if abs(distance_error) > 0.05 else 0.0
            
            

            
            # Publish command
            cmd = Twist()
            cmd.angular.z = angular_velocity
            cmd.linear.x = linear_velocity
            
            self.cmd_vel_pub.publish(cmd)

            # Check if docking is aligned
            if abs(distance_error) <= 0.05 and abs(angle_error) <= 0.05:
                self.dock_aligned = True
                self.is_docking = False
                self.get_logger().info("Docking completed.")

    # Callback function for the DockControl service
    def dock_control_callback(self, request, response):
        self.is_docking = True
        self.dock_aligned = False
        self.target_distance = request.distance
        self.target_orientation = request.orientation

        # Log a message indicating that docking has started
        self.get_logger().info("Docking started!")

        # Create a rate object to control the loop frequency
        rate = self.create_rate(2, self.get_clock())

        # Wait until the robot is aligned for docking
        while not self.dock_aligned:
            self.get_logger().info("Waiting for alignment...")
            rate.sleep()

        # Set the service response indicating success
        response.success = True
        response.message = "Docking control initiated"
        return response

# Main function to initialize the ROS2 node and spin the executor
def main(args=None):
    rclpy.init(args=args)

    my_robot_docking_controller = MyRobotDockingController()

    executor = MultiThreadedExecutor()
    executor.add_node(my_robot_docking_controller)

    executor.spin()

    my_robot_docking_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

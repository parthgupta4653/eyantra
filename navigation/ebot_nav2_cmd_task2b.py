#!/usr/bin/env python3
import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator
from geometry_msgs.msg import PoseStamped
import tf_transformations
from ebot_docking.srv import DockSw 
from payload_service.srv import PayloadSW
def create_pose_stamped(navigator, position_x, position_y, rotation_z):
    q_x, q_y, q_z, q_w = tf_transformations.quaternion_from_euler(0.0, 0.0, rotation_z)
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose.pose.position.x = position_x
    goal_pose.pose.position.y = position_y
    goal_pose.pose.position.z = 0.0
    goal_pose.pose.orientation.x = q_x
    goal_pose.pose.orientation.y = q_y
    goal_pose.pose.orientation.z = q_z
    goal_pose.pose.orientation.w = q_w
    return goal_pose


def main():
    # --- Init ROS2 communications and Simple Commander API ---
    rclpy.init()
    nav = BasicNavigator()
    
    # --- Set initial pose ---
    # !!! Comment if the initial pose is already set !!!
    initial_pose = create_pose_stamped(nav, 1.83, -9.05, 3.14)
   
    nav.setInitialPose(initial_pose)

    # --- Wait for Nav2 ---
    nav.waitUntilNav2Active()

    # --- Create some Nav2 goal poses ---
    goal_pose1 = create_pose_stamped(nav,  0.60, -2.450, 1.57)# 0.25 0 3.34
    goal_pose2 = create_pose_stamped(nav, 2.40, 2.35, -1.97)#0 2.35 0 -1.97
    goal_pose3 = create_pose_stamped(nav, -4.2, 2.80, -1.67)# 0 2.75 -1.17
    goal_pose4 = create_pose_stamped(nav,  0.55, -2.60, 3.34)#0.50 2.60 0
    # --- Going to one pose ---
    #nav.goToPose(goal_pose1)
    #while not nav.isTaskComplete():
            #feedback = nav.getFeedback()
            # print(feedback)

    # --- Follow Waypoints ---
    
    '''waypoints = [goal_pose3]
    #for i in range(3):
    nav.followWaypoints(waypoints)'''

    client_payload = nav.create_client(PayloadSW, '/payload_sw')
    client_dock = nav.create_client(DockSw, '/dock_control')

    def call_payload_service(receive: bool, drop: bool):
        if client_payload.wait_for_service(timeout_sec=1.0):
            request = PayloadSW.Request()
            request.receive = receive
            request.drop = drop
            future = client_payload.call_async(request)
            rclpy.spin_until_future_complete(nav, future)
            if future.result() is not None:
                nav.get_logger().info(f"Payload service call succeeded: receive={receive}, drop={drop}")
            else:
                nav.get_logger().warn("Payload service call failed or returned None!")
        else:
            nav.get_logger().warn("Payload service unavailable!")

    def call_dock_service(linear_dock: bool, orientation_dock: bool, distance: float, orientation: float):
        if client_dock.wait_for_service(timeout_sec=1.0):
            request = DockSw.Request()
            request.linear_dock = linear_dock
            request.orientation_dock = orientation_dock
            request.distance = distance
            request.orientation = orientation
            future = client_dock.call_async(request)
            rclpy.spin_until_future_complete(nav, future)
            if future.result() is not None:
                nav.get_logger().info("Dock service call succeeded.")
            else:
                nav.get_logger().warn("Dock service call failed or returned None!")
        else:
            nav.get_logger().warn("Dock service unavailable!")
    # Execute navigation tasks
    nav.goToPose(goal_pose1)
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        if feedback and feedback.distance_remaining < 0.5:  # Log only when close to the target
            print(f"Approaching goal_pose1: {feedback.distance_remaining:.2f} meters remaining")

        #print(feedback)
    call_payload_service(receive=True, drop=False)  # Receive payload at goal_pose1

    nav.goToPose(goal_pose2)
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        if feedback and feedback.distance_remaining < 0.5:
            print(f"Approaching goal_pose2: {feedback.distance_remaining:.2f} meters remaining")
        # print(feedback)
    call_dock_service(linear_dock=True, orientation_dock=True, distance=0.0, orientation=-1.57)
    call_payload_service(receive=False, drop=True)

    nav.goToPose(goal_pose4)
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        # print(feedback)
    call_payload_service(receive=True, drop=False)  # Receive payload at goal_pose1
    
    nav.goToPose(goal_pose3)
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        # print(feedback)
    call_dock_service(linear_dock=True, orientation_dock=True, distance=0.0, orientation=-1.57)
    call_payload_service(receive=False, drop=True)  # Drop payload at goal_pose3

    print(nav.getResult())

    # --- Shutdown ROS2 communications ---
    rclpy.shutdown()

if __name__ == '__main__':
    main()






'''#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav2_simple_commander.robot_navigator import BasicNavigator

from geometry_msgs.msg import PoseStamped
from math import radians
from tf_transformations import quaternion_from_euler

class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')

        # Initialize the navigator
        self.navigator = BasicNavigator()

        # Set the robot's initial position [x, y, theta]
        self.initial_position = [1.83, -9.05, 3.14]

        # Set goals: [x, y, theta]
        self.goals = [
            [-0.12, -2.35, 3.14],
            [1.86, 2.56, 0.97],
            [-3.84, 2.64, 2.78]
        ]

    def set_goal_pose(self, x, y, theta):
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()

        # Set position
        goal_pose.pose.position.x = x
        goal_pose.pose.position.y = y

        # Convert theta (radians) to quaternion for orientation
        quaternion = quaternion_from_euler(0, 0, theta)
        goal_pose.pose.orientation.x = quaternion[0]
        goal_pose.pose.orientation.y = quaternion[1]
        goal_pose.pose.orientation.z = quaternion[2]
        goal_pose.pose.orientation.w = quaternion[3]

        return goal_pose

    def follow_waypoints(self):
        # Wait until Nav2 is active
        self.navigator.waitUntilNav2Active()

        # Navigate to the initial position first
        self.get_logger().info("Navigating to initial position: [1.83, -9.05, 3.14]")
        initial_pose = self.set_goal_pose(self.initial_position[0], self.initial_position[1], self.initial_position[2])
        self.navigator.goToPose(initial_pose)

        while not self.navigator.isTaskComplete():
            feedback = self.navigator.getFeedback()
            if feedback and feedback.distance_remaining:
                self.get_logger().info(f"Distance remaining to initial position: {feedback.distance_remaining:.2f} meters")

        result = self.navigator.getResult()
        

        # Create waypoints from goals
        waypoints = []
        for goal in self.goals:
            waypoints.append(self.set_goal_pose(goal[0], goal[1], goal[2]))

        self.get_logger().info("Starting navigation to waypoints...")

        # Send waypoints to the navigator
        self.navigator.followWaypoints(waypoints)

        while not self.navigator.isTaskComplete():
            feedback = self.navigator.getFeedback()
            if feedback and feedback.distance_remaining:
                self.get_logger().info(f"Distance remaining to waypoint: {feedback.distance_remaining:.2f} meters")

        # Check result status
        result = self.navigator.getResult()
        

def main(args=None):
    rclpy.init(args=args)

    # Create WaypointNavigator node
    navigator = WaypointNavigator()

    # Start waypoint navigation
    navigator.follow_waypoints()

    navigator.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()'''

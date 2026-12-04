#!/usr/bin/python3
# -*- coding: utf-8 -*-

'''
*****************************************************************************************
*
*        		===============================================
*           		    Logistic coBot (LB) Theme (eYRC 2024-25)
*        		===============================================
*
*  This script should be used to implement Task 1B of Logistic coBot (LB) Theme (eYRC 2024-25).
*
*  This software is made available on an "AS IS WHERE IS BASIS".
*  Licensee/end user indemnifies and will keep e-Yantra indemnified from
*  any and all claim(s) that emanate from the use of the Software or
*  breach of the terms of this agreement.
*
*****************************************************************************************
'''

# Team ID:          1361
# Author List:		Divyaansh Dave, Ameya Bhagwat, Parth Gupta, Hetarth Bhatt
# Filename:		    task1b_boiler_plate.py
# Functions:
#			        [ Comma separated list of functions in this file ]
# Nodes:		    Add your publishing and subscribing node
#			        Publishing Topics  - [ /tf ]
#                   Subscribing Topics - [ /camera/aligned_depth_to_color/image_raw, /etc... ]


################### IMPORT MODULES #######################
import time
import rclpy
import sys
import cv2
import math
import tf2_ros
import numpy as np
from rclpy.node import Node
from tf2_ros.buffer import Buffer
from tf2_ros import TransformException
from tf2_ros.transform_listener import TransformListener
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import CompressedImage, Image
from sensor_msgs.msg import JointState
from pymoveit2 import MoveIt2
from pymoveit2.robots import ur5
from linkattacher_msgs.srv import AttachLink, DetachLink
from std_msgs.msg import Header
from geometry_msgs.msg import TwistStamped
from math import sin, cos
from servo_msgs.srv import ServoLink
from std_srvs.srv import Trigger
##################### FUNCTION DEFINITIONS #######################

def calculate_rectangle_area(coordinates):
    '''
    Description:    Function to calculate area or detected aruco

    Args:
        coordinates (list):     coordinates of detected aruco (4 set of (x,y) coordinates)

    Returns:
        area        (float):    area of detected aruco
        width       (float):    width of detected aruco
    '''

    ############ Function VARIABLES ############

    # You can remove these variables after reading the instructions. These are just for sample.

    area = None
    width = None
    top_left = coordinates[0][0]
    top_right = coordinates[0][1]
    bottom_right = coordinates[0][2]
    bottom_left = coordinates[0][3]
    ############ ADD YOUR CODE HERE ############
    width = np.linalg.norm(top_right - top_left)
    height = np.linalg.norm(bottom_left - top_left)
    area  = height*width

    # INSTRUCTIONS & HELP : 
    #	->  Recevice coordiantes from 'detectMarkers' using cv2.aruco library 
    #       and use these coordinates to calculate area and width of aruco detected.
    #	->  Extract values from input set of 4 (x,y) coordinates 
    #       and formulate width and height of aruco detected to return 'area' and 'width'.

    ############################################

    return area, width

def get_pitch(R):
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    
    # Pitch calculation (rotation around y-axis)
    pitch = np.arctan2(-R[2, 0], sy)

    return pitch 

def detect_aruco(image):
    '''
    Description:    Function to perform aruco detection and return each detail of aruco detected 
                    such as marker ID, distance, angle, width, center point location, etc.

    Args:
        image                   (Image):    Input image frame received from respective camera topic

    Returns:
        center_aruco_list       (list):     Center points of all aruco markers detected
        distance_from_rgb_list  (list):     Distance value of each aruco markers detected from RGB camera
        angle_aruco_list        (list):     Angle of all pose estimated for aruco marker
        width_aruco_list        (list):     Width of all detected aruco markers
        ids                     (list):     List of all aruco marker IDs detected in a single frame 
    '''

    ############ Function VARIABLES ############

    # ->  You can remove these variables if needed. These are just for suggestions to let you get started

    # Use this variable as a threshold value to detect aruco markers of certain size.
    # Ex: avoid markers/boxes placed far away from arm's reach position  
    aruco_area_threshold = 1500

    # The camera matrix is defined as per camera info loaded from the plugin used. 
    # You may get this from /camer_info topic when camera is spawned in gazebo.
    # Make sure you verify this matrix once if there are calibration issues.
    cam_mat = np.array([[931.1829833984375, 0.0, 640.0], [0.0, 931.1829833984375, 360.0], [0.0, 0.0, 1.0]])

    # The distortion matrix is currently set to 0. 
    # We will be using it during Stage 2 hardware as Intel Realsense Camera provides these camera info.
    dist_mat = np.array([0.0,0.0,0.0,0.0,0.0])

    # We are using 150x150 aruco marker size
    size_of_aruco_m = 0.15


    obj_points = np.array([
        [-size_of_aruco_m/2, size_of_aruco_m/2, 0],
        [size_of_aruco_m/2, size_of_aruco_m/2, 0],
        [size_of_aruco_m/2, -size_of_aruco_m/2, 0],
        [-size_of_aruco_m/2, -size_of_aruco_m/2, 0]
    ])


    # You can remove these variables after reading the instructions. These are just for sample.
    center_aruco_list = []
    distance_from_rgb_list = []
    angle_aruco_list = []
    width_aruco_list = []
    ids_list = []
 
    ############ ADD YOUR CODE HERE ############

    # INSTRUCTIONS & HELP : 

    #	->  Convert input BGR image to GRAYSCALE for aruco detection
    gray_image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    # gray_image = image
    

    #   ->  Use these aruco parameters-
    #       ->  Dictionary: 4x4_50 (4x4 only until 50 aruco IDs)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = cv2.aruco.DetectorParameters()

    #   ->  Detect aruco marker in the image and store 'corners' and 'ids'
    #       ->  HINT: Handle cases for empty markers detection. 
    # Create the ArUco detector
    detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)
    # Detect the markers
    # corners, ids, rejected = detector.detectMarkers(gray_image,aruco_dict,parameters = parameters,
                                                #    cameraMatrix = cam_mat,distCoeff = 0)
    corners, ids, rejected = detector.detectMarkers(gray_image)
    frame = image
    
    tvecs =[]
    rvecs = []

    if len(corners) > 0:
    #   ->  Draw detected marker on the image frame which will be shown later
        cv2.aruco.drawDetectedMarkers(frame,corners,ids)

    #   ->  Loop over each marker ID detected in frame and calculate area using function defined above (calculate_rectangle_area(coordinates))
    #   ->  Remove tags which are far away from arm's reach positon based on some threshold defined
        for i in range(len(ids)):
            area ,width  = calculate_rectangle_area(corners[i])
            if(area >= aruco_area_threshold):
    #   ->  Calculate center points aruco list using math and distance from RGB camera using pose estimation of aruco marker
                c = np.mean(corners[i][0], axis=0)
                center_aruco_list.append((c[0], c[1]))
                width_aruco_list.append(width)
                ret, rvec, tvec = cv2.solvePnP(obj_points, corners[i][0], cam_mat, dist_mat)
                if ret:
                    if tvec[2][0] > 0:
                        tvec_inverted = np.array([[-tvec[0][0]], [-tvec[1][0]], [-tvec[2][0]]]) 
                        cv2.drawFrameAxes(frame, cam_mat, dist_mat, rvec, tvec_inverted, 0.1)
                        # distance_from_rgb_list.append(-tvec[2][0])
                    else:
                        cv2.drawFrameAxes(frame, cam_mat, dist_mat, rvec, tvec, 0.1)
                    tvec2 = np.array([tvec[0][0], tvec[1][0], tvec[2][0]])
                    distance = np.linalg.norm(tvec2)
                    distance_from_rgb_list.append(distance)
                    tvecs.append(tvec)
                    rvecs.append(rvec)
    #   ->  Draw frame axes from coordinates received using pose estimation
    #   ->  HINT: You may use 'cv2.drawFrameAxes'
                    

                    # Distance from the camera is the Z component of the translation vector

                    # Calculate the angle from the rotation vector (rvec)
                    rotation_matrix, _ = cv2.Rodrigues(rvec)
                    pitch_angle_radians = get_pitch(rotation_matrix)
                    angle = np.linalg.norm(rvec)
                    angle_aruco_list.append(rvec[2][0])

                    # Save the detected marker ID
                    ids_list.append(ids[i][0])


    #       ->  HINT: You may use numpy for center points and 'estimatePoseSingleMarkers' from cv2 aruco library for pose estimation

     
            
           

    ############################################

    return center_aruco_list, distance_from_rgb_list, angle_aruco_list, width_aruco_list, ids_list , tvecs,rvecs


##################### CLASS DEFINITION #######################

class aruco_tf(Node):

    def __init__(self):
        '''
        Description:    Initialization of class aruco_tf
                        All classes have a function called __init__(), which is always executed when the class is being initiated.
                        The __init__() function is called automatically every time the class is being used to create a new object.
                        You can find more on this topic here -> https://www.w3schools.com/python/python_classes.asp
        '''

        super().__init__('aruco_tf_publisher')                                    # registering node
        print("ho")
        ############ Topic SUBSCRIPTIONS ############

        self.color_cam_sub = self.create_subscription(Image, '/camera/color/image_raw', self.colorimagecb, 10)
        self.depth_cam_sub = self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', self.depthimagecb, 10)
        self.subscription = self.create_subscription(JointState,'/joint_states',self.joint_states_callback,10)
        self.arm_client = self.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 10)
        ############ Constructor VARIABLES/OBJECTS ############

        image_processing_rate = 0.2                                                     # rate of time to process image (seconds)
        self.bridge = CvBridge()                                                        # initialise CvBridge object for image conversion
        self.tf_buffer = tf2_ros.buffer.Buffer()                                        # buffer time used for listening transforms
        self.listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)                                    # object as transform broadcaster to send transform wrt some frame_id
        self.timer = self.create_timer(image_processing_rate, self.process_image)       # creating a timer based function which gets called on every 0.2 seconds (as defined by 'image_processing_rate' variable)
        
        self.cv_image = None                                                            # colour raw image variable (from colorimagecb())
        self.depth_image = None                                                         # depth image variable (from depthimagecb())


        #self.callback_group = ReentrantCallbackGroup()
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=ur5.joint_names(),
            base_link_name=ur5.base_link_name(),
            end_effector_name=ur5.end_effector_name(),
            group_name=ur5.MOVE_GROUP_ARM,
        )
        self.id = None
        self.joint_angles = None
        self.pos = []
        self.ebot_pos = []
        self.stage = 0
        self.done = []
        self.timer2 = self.create_timer(0.2, self.move_arm)
        self.d = {}
        #
        self.start_servo()
        self.rotate_arm()
    '''
    ___CLASS___

    Description:    Class which servers purpose to define process for detecting aruco marker and publishing tf on pose estimated.
    '''
    def joint_states_callback(self, msg):
        """Update stored joint angles on each /joint_states message."""
        self.joint_angles = msg.position
        print(self.joint_angles)

    def start_servo(self):
        client = self.create_client(Trigger, '/servo_node/start_servo')
        if not client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("Service '/servo_node/start_servo' not available")
        request = Trigger.Request()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        
        print(future.result())

    def grip_attach(self, model1_name, link1_name, model2_name, link2_name):
        client = self.create_client(AttachLink, "/GripperMagnetON")
        while not client.wait_for_service(1):
            self.get_logger().warn("Waiting for service... ")
        request = AttachLink.Request()
        request.model1_name = model1_name
        request.link1_name = link1_name
        request.model2_name = model2_name
        request.link2_name = link2_name
        future = client.call_async(request)
        #rclpy.spin_until_future_complete(self, future)
        self.stage = 2
        #print(future.result())

    def rotate_arm(self):
        request = TwistStamped()
        request.header.frame_id = ur5.base_link_name()
        request.twist.angular.y = 4.8
        for i in range(375):
            request.header = Header()
            request.header.stamp = self.get_clock().now().to_msg()
            self.arm_client.publish(request)
            print(i)
            time.sleep(0.008)

    def move_arm(self):
        if(self.joint_angles == None or len(self.pos) == 0): return
        angles =  list(self.joint_angles)
        curr_pos = [-(0.082 * sin(angles[0]) * cos(angles[4]) + 0.109 * sin(angles[0]) -   0.082 * sin(angles[4]) * cos(angles[0]) * cos(angles[1] + angles[2] + angles[3]) +  0.094 * sin(angles[1] + angles[2] + angles[3]) * cos(angles[0]) -   0.425 * cos(angles[0]) * cos(angles[1]) - 0.392 * cos(angles[0]) * cos(angles[1] + angles[2])),-(-0.082 * sin(angles[0]) * sin(angles[4]) * cos(angles[1] + angles[2] + angles[3]) +   0.094 * sin(angles[0]) * sin(angles[1] + angles[2] + angles[3]) -    0.425 * sin(angles[0]) * cos(angles[1]) - 0.392 * sin(angles[0]) * cos(angles[1] + angles[2]) -    0.082 * cos(angles[0]) * cos(angles[4]) - 0.109 * cos(angles[0])),-0.425 * sin(angles[1]) - 0.082 * sin(angles[4]) * sin(angles[1] + angles[2] + angles[3]) -  0.392 * sin(angles[1] + angles[2]) - 0.094 * cos(angles[1] + angles[2] + angles[3]) + 0.089]
        distance = ((self.pos[0] - curr_pos[0]) ** 2 + (self.pos[1] - curr_pos[1]) ** 2 + (self.pos[2] - curr_pos[2]) ** 2) ** 0.5
        if(self.stage == 0 or self.stage == 2):
            if(distance > 0.05):
                request = TwistStamped()
                request.header.frame_id = ur5.base_link_name()
                request.twist.angular.x = 0.0
                request.twist.angular.y = 0.0
                request.twist.angular.z = 0.0
                request.header = Header()
                request.header.stamp = self.get_clock().now().to_msg()
                request.twist.linear.x = (self.pos[0] - curr_pos[0])/distance * 0.75
                request.twist.linear.y = (self.pos[1] - curr_pos[1])/distance * 0.75
                request.twist.linear.z = (self.pos[2] - curr_pos[2])/distance * 0.75
                self.arm_client.publish(request)
                print(distance)
                #time.sleep(0.008)
            else:
                self.stage += 1

    def remove_box(self, box_name):
        client = self.create_client(ServoLink, '/SERVOLINK')
        while not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Servo service not available, waiting again...')
        req = ServoLink.Request()
        req.box_name = box_name
        req.box_link = 'link'
        future = client.call_async(req)
        #rclpy.spin_until_future_complete(self, future)
        
        #print(future.result())
        self.stage = 0
            

    def grip_detach(self, model1_name, link1_name, model2_name, link2_name):
        client = self.create_client(DetachLink, "/GripperMagnetOFF")
        while not client.wait_for_service(1):
            self.get_logger().warn("Waiting for service... ")
        request = DetachLink.Request()
        request.model1_name = model1_name
        request.link1_name = link1_name
        request.model2_name = model2_name
        request.link2_name = link2_name
        future = client.call_async(request)
        #rclpy.spin_until_future_complete(self, future)
        
        #print(future.result())
    
    '''def Move_Box(self):
        self.move_arm(self.pos[0], self.pos[1], self.pos[2])
        self.moveit2.wait_until_executed()
        self.grip_attach(f'box{self.id}', "link", "ur5", "wrist_3_link")
        print("ho ha")
        self.move_arm(self.ebot_pos[0], self.ebot_pos[1], self.ebot_pos[2])
        self.moveit2.wait_until_executed()
        self.grip_detach(f'box{self.id}', "link", "ur5", "wrist_3_link")
        print("ho ha2")
        self.remove_box(f'box{self.id}')
        print("ho ha3")
        time.sleep(1)'''

    def depthimagecb(self, data):
        '''
        Description:    Callback function for aligned depth camera topic. 
                        Use this function to receive image depth data and convert to CV2 image

        Args:
            data (Image):    Input depth image frame received from aligned depth camera topic

        Returns:
        '''

        ############ ADD YOUR CODE HERE ############
        bridge = CvBridge()
        self.depth_image = bridge.imgmsg_to_cv2(data, desired_encoding='passthrough')

        # INSTRUCTIONS & HELP : 

        #	->  Use data variable to convert ROS Image message to CV2 Image type

        #   ->  HINT: You may use CvBridge to do the same

        ############################################


    def colorimagecb(self, data):
        '''
        Description:    Callback function for colour camera raw topic.
                        Use this function to receive raw image data and convert to CV2 image

        Args:
            data (Image):    Input coloured raw image frame received from image_raw camera topic

        Returns:
        '''

        ############ ADD YOUR CODE HERE ############
        br = CvBridge()
        # INSTRUCTIONS & HELP : 
        self.cv_image = br.imgmsg_to_cv2(data, desired_encoding='bgr8')
        
        #	->  Use data variable to convert ROS Image message to CV2 Image type

        #   ->  HINT:   You may use CvBridge to do the same
        #               Check if you need any rotation or flipping image as input data maybe different than what you expect to be.
        #               You may use cv2 functions such as 'flip' and 'rotate' to do the same

        ############################################

    def Rot_to_Q(self,R):
        w = np.sqrt(1+R[0,0]+R[1,1] + R[2,2])/2
        x = (R[2,1] - R[1,2])/(4*w)
        y = (R[0,2] - R[2,0])/(4*w)
        z = (R[1,0] - R[0,1])/(4*w)
        return [x,y,z,w]
    def euler_to_quaternion(self, roll, pitch, yaw):
        '''
        Convert Euler angles to quaternion
        '''
        qx = np.sin(roll / 2) * np.cos(pitch / 2) * np.cos(yaw / 2) - np.cos(roll / 2) * np.sin(pitch / 2) * np.sin(yaw / 2)
        qy = np.cos(roll / 2) * np.sin(pitch / 2) * np.cos(yaw / 2) + np.sin(roll / 2) * np.cos(pitch / 2) * np.sin(yaw / 2)
        qz = np.cos(roll / 2) * np.cos(pitch / 2) * np.sin(yaw / 2) - np.sin(roll / 2) * np.sin(pitch / 2) * np.cos(yaw / 2)
        qw = np.cos(roll / 2) * np.cos(pitch / 2) * np.cos(yaw / 2) + np.sin(roll / 2) * np.sin(pitch / 2) * np.sin(yaw / 2)
        return [qx, qy, qz, qw]

    def publish_object_transform(self, base_frame_id, child_frame_id, x, y, z, quaternion):
        '''
        Publish the transform between the object frame and base_link
        '''
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = base_frame_id
        transform.child_frame_id = child_frame_id
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z
        print(f"Published coordinates: x = {x}, y = {y}, z = {z}")

        transform.transform.rotation.x = quaternion[0]
        transform.transform.rotation.y = quaternion[1]
        transform.transform.rotation.z = quaternion[2]
        transform.transform.rotation.w = quaternion[3]

        # Publish the transform
        self.tf_broadcaster.sendTransform(transform)

    def process_image(self):
        '''
        Description:    Timer function used to detect aruco markers and publish tf on estimated poses.

        Args:
        Returns:
        '''

        ############ Function VARIABLES ############

        # These are the variables defined from camera info topic such as image pixel size, focalX, focalY, etc.
        # Make sure you verify these variable values once. As it may affect your result.
        # You can find more on these variables here -> http://docs.ros.org/en/melodic/api/sensor_msgs/html/msg/CameraInfo.html
        
        sizeCamX = 1280
        sizeCamY = 720
        centerCamX = 640 
        centerCamY = 360
        focalX = 931.1829833984375
        focalY = 931.1829833984375
            

        ############ ADD YOUR CODE HERE ############

        # INSTRUCTIONS & HELP :
        #	->  Get aruco center, distance from rgb, angle, width and ids list from 'detect_aruco_center' defined above
        image = self.cv_image
        if image is None:
            self.get_logger().info("No color image received yet. Retrying...")
            return
        centres, distance_from_rgb, angles, widths, ids,tvecs,rvecs = detect_aruco(self.cv_image)

        #   ->  Loop over detected box ids received to calculate position and orientation transform to publish TF 
        for i, marker_id in enumerate(ids):

        #   ->  Use this equation to correct the input aruco angle received from cv2 aruco function 'estimatePoseSingleMarkers' here
        #       It's a correction formula- 
        #       angle_aruco = (0.788*angle_aruco) - ((angle_aruco**2)/3160)
            angle_aruco = angles[i]
            angle_aruco = (0.788*angle_aruco) - ((angle_aruco**2)/3160)
          
            # L = [0,math.pi/2,-math.pi/2]
        
            # for m in L:
            #     for j in L:
            #         for k in L:
            #             # print(i,j,k)
            #             print("eular angles: ",m,j,k)

        #   ->  Then calculate quaternions from roll pitch yaw (where, roll and pitch are 0 while yaw is corrected aruco_angle)
            # quaternion = self.Rot_to_Q(rotation_matrix)
            # quaternion = self.euler_to_quaternion(-math.pi/2,0,angle_aruco)

            quaternion = self.euler_to_quaternion(0, math.pi, (angle_aruco) + math.pi/2)
            
            # if (angle_aruco > 1.6) or (angle_aruco < -1.6) :
            #     quaternion = self.euler_to_quaternion(0, 0, -(angle_aruco - math.pi/2))
            # else:
            #     quaternion = self.euler_to_quaternion(0, 0, -(angle_aruco - math.pi/2))


        #   ->  Use center_aruco_list to get realsense depth and log them down. (divide by 1000 to convert mm to m)
            cX, cY = centres[i]
            distance_from_rgb1 = distance_from_rgb[i] 
        #   ->  Use this formula to rectify x, y, z based on focal length, center value and size of image
            # tvecs[i][2][0] = tvecs[i][2][0]* (sizeCamX - cX - centerCamX) / focalX
            x = distance_from_rgb1* (sizeCamX - cX - centerCamX) / focalX
            y = distance_from_rgb1* (sizeCamY - cY - centerCamY) / focalY
            z = distance_from_rgb1
                # x2 = tvecs[i][2][0] + 0.478
            
            x1 = tvecs[i][0][0] - 0.97
            y1 = tvecs[i][1][0] 
            z1 = tvecs[i][2][0] + 1.04


        #       where, 
        #               cX, and cY from 'center_aruco_list'
        #               distance_from_rgb is depth of object calculated in previous step
        #               sizeCamX, sizeCamY, centerCamX, centerCamY, focalX and focalY are defined above

        #   ->  Now, mark the center points on image frame using cX and cY variables with help of 'cv2.cirle' function 
            cv2.circle(image, (int(cX), int(cY)), 5, (0, 255, 0), -1)

            frame_id = 'camera_link'
            child_frame_id = f'cam_{marker_id}'
            x = -0.671720363*tvecs[i][2][0] + 0.00159265168*tvecs[i][0][0] +  0.740803090*tvecs[i][1][0] + 1.152
            y = tvecs[i][2][0]*(-0.00106981792) + tvecs[i][0][0]*(-0.999998732) + tvecs[i][1][0] * 0.00117984278 + 0.02
            z = tvecs[i][2][0]* 0.740804029  + tvecs[i][1][0]* 0.671721215 + 1.2379
            if marker_id != 12:
                z1 = 0.15 - 0.03
                self.d[marker_id] = [x,-y,z1+0.05]
            else:
                x = 0.49365538358688354
                y = 0.0
                z1 = -0.25 - 0.025
                self.ebot_pos = [x, -y, 0.2359]

            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = frame_id
            transform.child_frame_id = child_frame_id
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.translation.z = z
            transform.transform.rotation.x = quaternion[0]
            transform.transform.rotation.y = quaternion[1]
            transform.transform.rotation.z = quaternion[2]
            transform.transform.rotation.w = quaternion[3]

            self.tf_broadcaster.sendTransform(transform)
        #   ->  Here, till now you receive coordinates from camera_link to aruco marker center position. 
        #       So, publish this transform w.r.t. camera_link using Geometry Message - TransformStamped 
        #       so that we will collect it's position w.r.t base_link in next step.
        #       Use the following frame_id-
        #           frame_id = 'camera_link'
        #           child_frame_id = 'cam_<marker_id>'          Ex: cam_20, where 20 is aruco marker ID

            if tvecs[i][0][0] > 0:
                x2 = tvecs[i][2][0] + 0.478
            else:
                 x2 = tvecs[i][2][0] - 0.478


            
                
            base_frame_id = 'base_link'
            object_child_frame_id = f'obj_{marker_id}'
            self.publish_object_transform(frame_id, child_frame_id, tvecs[i][2][0],tvecs[i][0][0],z1, quaternion)
            self.publish_object_transform(base_frame_id, object_child_frame_id, x,-y,z1,quaternion)
            

                    
                #   ->  Then finally lookup transform between base_link and obj frame to publish the TF
                #       You may use 'lookup_transform' function to pose of obj frame w.r.t base_link 
            try:
                t = self.tf_buffer.lookup_transform( base_frame_id, object_child_frame_id, rclpy.time.Time())       # look up for the transformation between 'obj_1' and 'base_link' frames
                self.get_logger().info(f'Successfully received data!')
            except TransformException as e:
                self.get_logger().info(f'Could not transform {base_frame_id} to {object_child_frame_id}: {e}')
                return

            # Logging transform data...
            self.get_logger().info(f'Translation X:  {t.transform.translation.x}')
            self.get_logger().info(f'Translation Y:  {t.transform.translation.y}')
            self.get_logger().info(f'Translation Z:  {t.transform.translation.z}')
            self.get_logger().info(f'Rotation X:  {t.transform.rotation.x}')                                # NOTE: rotations are in quaternions
            self.get_logger().info(f'Rotation Y:  {t.transform.rotation.y}')
            self.get_logger().info(f'Rotation Z:  {t.transform.rotation.z}')
            self.get_logger().info(f'Rotation W:  {t.transform.rotation.w}')
            
        #   ->  And now publish TF between object frame and base_link
        #       Use the following frame_id-
        #           frame_id = 'base_link'
        #           child_frame_id = 'obj_<marker_id>'          Ex: obj_20, where 20 is aruco marker ID

        #   ->  At last show cv2 image window having detected markers drawn and center points located using 'cv2.imshow' function.
        #       Refer MD book on portal for sample image -> https://portal.e-yantra.org/
            cv2.imshow('Detected Markers', image)
            cv2.waitKey(1)
            #time.sleep(1)
        if(self.stage == 0):
            for id in self.d.keys():
                if(id not in self.done):
                    self.id = id
                    break
            if self.id is not None:   
                self.pos = self.d[self.id]
            print(self.id)
        if(self.stage == 1):
            self.grip_attach(f'box{self.id}', "link", "ur5", "wrist_3_link")
            print("attach")
            self.stage = 2
            #time.sleep(1)
        if(self.stage == 2):
            self.pos = self.ebot_pos
        if(self.stage == 3):
            self.grip_detach(f'box{self.id}', "link", "ur5", "wrist_3_link")
            self.remove_box(f'box{self.id}')
            print("dettach")

            self.stage = 0
            #del d[self.id]
            self.done.append(self.id)
            self.pos = []
            #time.sleep(1)


                    #   ->  NOTE:   The Z axis of TF should be pointing inside the box (Purpose of this will be known in task 1C)
                    #               Also, auto eval script will be judging angular difference as well. So, make sure that Z axis is inside the box (Refer sample images on Portal - MD book)

                    ############################################
class FrameListener(Node):

    def __init__(self):

        super().__init__('sample_tf2_frame_listener')                                                   # node initialisation
        self.tf_buffer = Buffer()                                                                       # initializing transform buffer object
        self.tf_listener = TransformListener(self.tf_buffer, self)                                      # initializing transform listner object
        self.timer = self.create_timer(1.0, self.on_timer)                                              # call 'on_timer' function every second

    def on_timer(self):

        from_frame_rel = 'obj_1'                                                                        # frame from which transfrom has been sent
        to_frame_rel = 'base_link'                                                                      # frame to which transfrom has been sent

        try:
            t = self.tf_buffer.lookup_transform( to_frame_rel, from_frame_rel, rclpy.time.Time())       # look up for the transformation between 'obj_1' and 'base_link' frames
            self.get_logger().info(f'Successfully received data!')
        except TransformException as e:
            self.get_logger().info(f'Could not transform {to_frame_rel} to {from_frame_rel}: {e}')
            return

        # Logging transform data...
        self.get_logger().info(f'Translation X:  {t.transform.translation.x}')
        self.get_logger().info(f'Translation Y:  {t.transform.translation.y}')
        self.get_logger().info(f'Translation Z:  {t.transform.translation.z}')
        self.get_logger().info(f'Rotation X:  {t.transform.rotation.x}')                                # NOTE: rotations are in quaternions
        self.get_logger().info(f'Rotation Y:  {t.transform.rotation.y}')
        self.get_logger().info(f'Rotation Z:  {t.transform.rotation.z}')
        self.get_logger().info(f'Rotation W:  {t.transform.rotation.w}')

##################### FUNCTION DEFINITION #######################

def main():
    rclpy.init(args=sys.argv) # initialisation

    node = rclpy.create_node('aruco_tf_process') # creating ROS node

    node.get_logger().info('Node created: Aruco tf process') # logging information

    aruco_tf_class = aruco_tf() # creating a new object for class 'aruco_tf'
    #executor = MultiThreadedExecutor(32)
    #executor.add_node(aruco_tf_class)
    rclpy.spin(aruco_tf_class)
    #executor.spin()

    aruco_tf_class.destroy_node() # destroy node after spin ends

    rclpy.shutdown() # shutdown process


if __name__ == '__main__':
    main()
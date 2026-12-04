#!/usr/bin/env python3
from threading import Thread
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import MoveIt2
from pymoveit2.robots import ur5
from linkattacher_msgs.srv import AttachLink, DetachLink
from std_srvs.srv import Trigger
from std_msgs.msg import Header
from geometry_msgs.msg import TwistStamped
from math import sin, cos
from servo_msgs.srv import ServoLink
import time

def start_servo(node):
    client = node.create_client(Trigger, '/servo_node/start_servo')
    if not client.wait_for_service(timeout_sec=3.0):
        node.get_logger().error("Service '/servo_node/start_servo' not available")
    request = Trigger.Request()
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    
    if future.result() is not None:
        print(future.result())
    
def grip_attach_call(node, model1_name,link1_name,model2_name,link2_name):
    client = node.create_client(AttachLink,"/GripperMagnetON")
    while not client.wait_for_service(1):
        node.get_logger().warn( "Waiting for service... " )
    request = AttachLink.Request()
    request.model1_name = model1_name
    request.link1_name = link1_name
    request.model2_name = model2_name
    request.link2_name = link2_name
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    
    if future.result() is not None:
        print(future.result())

def rotate_arm(node,client):
    request = TwistStamped()
    request.header.frame_id = ur5.base_link_name()
    request.twist.linear.x =  0.0
    request.twist.linear.y =  0.0
    request.twist.linear.z =  0.0
    request.twist.angular.x = 0.0
    request.twist.angular.y = 4.8
    request.twist.angular.z = 0.0
    print(request)
    i = 0
    while i<210:
        request.header = Header()
        request.header.stamp = node.get_clock().now().to_msg()
        response = client.publish(request)
        print(response)
        i+=1
        print(i)
        time.sleep(0.008)

def get_pos(node):
    client = node.create_client(Trigger, '/get_angles')
    while not client.wait_for_service(timeout_sec=1.0):
        node.get_logger().warn('Waiting for the joint angle service...')

    request = Trigger.Request()
    print("heaefaf")
    future = client.call_async(request)
    print("dgegdrg")
    rclpy.spin_until_future_complete(node, future)
    angles = [float(x) for x in future.result().message.split()]
    print(angles)
    curr_pos = [-(0.082*sin(angles[0])*cos(angles[4]) + 0.109*sin(angles[0]) - 0.082*sin(angles[4])*cos(angles[0])*cos(angles[1] + angles[2] + angles[3]) + 0.094*sin(angles[1] + angles[2] + angles[3])*cos(angles[0]) - 0.425*cos(angles[0])*cos(angles[1]) - 0.392*cos(angles[0])*cos(angles[1] + angles[2])),-(-0.082*sin(angles[0])*sin(angles[4])*cos(angles[1] + angles[2] + angles[3]) + 0.094*sin(angles[0])*sin(angles[1] + angles[2] + angles[3]) - 0.425*sin(angles[0])*cos(angles[1]) - 0.392*sin(angles[0])*cos(angles[1] + angles[2]) - 0.082*cos(angles[0])*cos(angles[4]) - 0.109*cos(angles[0])),-0.425*sin(angles[1]) - 0.082*sin(angles[4])*sin(angles[1] + angles[2] + angles[3]) - 0.392*sin(angles[1] + angles[2]) - 0.094*cos(angles[1] + angles[2] + angles[3]) + 0.089]
    return curr_pos

def move_arm(node,x,y,z,curr_pos):
    client = node.create_publisher(TwistStamped,"/servo_node/delta_twist_cmds",10)
    request = TwistStamped()
    request.header.frame_id = ur5.base_link_name()
    request.twist.linear.x =  (x - curr_pos[0])
    request.twist.linear.y =  (y - curr_pos[1])
    request.twist.linear.z =  (z - curr_pos[2])
    request.twist.angular.x = 0.0
    request.twist.angular.y = 0.0
    request.twist.angular.z = 0.0
    print(request)
    distance = ((x - curr_pos[0])**2+(y - curr_pos[1])**2+(z - curr_pos[2])**2)**0.5
    print(distance)
    while distance>0.05:
        distance = ((x - curr_pos[0])**2+(y - curr_pos[1])**2+(z - curr_pos[2])**2)**0.5
        curr_pos = get_pos(node)
        request.header = Header()
        request.header.stamp = node.get_clock().now().to_msg()
        response = client.publish(request)
        print(distance)
        time.sleep(0.008)
    print(curr_pos)
    #print(response)
    return curr_pos
    

def rm_box(node, box_name):
    client = node.create_client(ServoLink, '/SERVOLINK')

    while not client.wait_for_service(timeout_sec=1.0):
        node.get_logger().info('Servo service not available, waiting again...')

    req = ServoLink.Request()
    req.box_name =  box_name      
    req.box_link  = 'link'       
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    
    if future.result() is not None:
        print(future.result())


def grip_detach_call(node, model1_name,link1_name,model2_name,link2_name):
    client = node.create_client(DetachLink,"/GripperMagnetOFF")
    while not client.wait_for_service(1):
        node.get_logger().warn( "Waiting for service... " )
    request = DetachLink.Request()
    request.model1_name = model1_name
    request.link1_name = link1_name
    request.model2_name = model2_name
    request.link2_name = link2_name
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    
    if future.result() is not None:
        print(future.result())


def main():
    rclpy.init()


    node = Node("task2a_a")
    node2 = Node("task2a_b")
    callback_group = ReentrantCallbackGroup()

    moveit2 = MoveIt2(
        node=node,
        joint_names=ur5.joint_names(),
        base_link_name=ur5.base_link_name(),
        end_effector_name=ur5.end_effector_name(),
        group_name=ur5.MOVE_GROUP_ARM,
        callback_group=callback_group,
    )

    executor = rclpy.executors.MultiThreadedExecutor(32)
    executor.add_node(node)
    executor_thread = Thread(target=executor.spin, daemon=True, args=())
    executor_thread.start()
    client = node.create_publisher(TwistStamped,"/servo_node/delta_twist_cmds",10)
    start_servo(node)
    curr_pos = [0.177, 0.1126, 0.471]
    rotate_arm(node,client)
    moveit2.wait_until_executed()
    #start_servo(node)
    curr_pos = move_arm(node,0.5,0.5,0.5, curr_pos)
    moveit2.wait_until_executed()
    grip_attach_call(node, "box49", "link", "ur5", "wrist_3_link")
    print("ho ha")
    #curr_pos = move_arm(node,0.5,0.5,0.5, curr_pos)
    grip_detach_call(node, "box49", "link", "ur5", "wrist_3_link")
    print("ho ha2")
    rm_box(node, "box49")
    print("ho ha3")

    rclpy.shutdown()
    exit(0)


if __name__ == "__main__":
    main()

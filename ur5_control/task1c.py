#!/usr/bin/env python3
from threading import Thread
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import MoveIt2
from pymoveit2.robots import ur5
from linkattacher_msgs.srv import AttachLink
from linkattacher_msgs.srv import DetachLink


def grip_attach_call(node, model1_name,link1_name,model2_name,link2_name):
    client = node.create_client(AttachLink,"/GripperMagnetON")
    while not client.wait_for_service(1):
        node.get_logger().warn( "Waiting for service... " )
    request = AttachLink.Request()
    request.model1_name = model1_name
    request.link1_name = link1_name
    request.model2_name = model2_name
    request.link2_name = link2_name
    response = client.call(request)
    print(response)

    


def grip_detach_call(node, model1_name,link1_name,model2_name,link2_name):
    client = node.create_client(DetachLink,"/GripperMagnetOFF")
    while not client.wait_for_service(1):
        node.get_logger().warn( "Waiting for service... " )
    request = DetachLink.Request()
    request.model1_name = model1_name
    request.link1_name = link1_name
    request.model2_name = model2_name
    request.link2_name = link2_name
    response = client.call(request)
    print(response)


def main():
    rclpy.init()


    node = Node("task1c")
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

    node.get_logger().info("Moving to Box49")
    moveit2.move_to_configuration([-0.45, -0.47, 1.10, -2.18, -1.57, 2.70])
    moveit2.wait_until_executed()
    grip_attach_call(node, "box49", "link", "ur5", "wrist_3_link")
    moveit2.move_to_configuration([0.035, -1.90, -1.64, -2.74, -1.76, 3.14])
    moveit2.wait_until_executed()
    grip_detach_call(node, "box49", "link", "ur5", "wrist_3_link")

    node.get_logger().info("Moving to Box3")
    moveit2.move_to_configuration([0.35, -0.24, 0.65, -1.97, -1.55, 3.51])
    moveit2.wait_until_executed()
    grip_attach_call(node, "box3", "link", "ur5", "wrist_3_link")
    moveit2.move_to_configuration([0.07, -2.34, -0.68, -3.26, -1.73, 3.14])
    moveit2.wait_until_executed()
    grip_detach_call(node, "box3", "link", "ur5", "wrist_3_link")

    node.get_logger().info("Moving to Box1")
    moveit2.move_to_configuration([-1.27, -1.52, 1.45, -3.07, -1.95, 3.16])
    moveit2.wait_until_executed()
    grip_attach_call(node, "box1", "link", "ur5", "wrist_3_link")
    moveit2.move_to_configuration([0.57, -2.09, -1.06, -3.23, -1.31, 3.19])
    moveit2.wait_until_executed()
    grip_detach_call(node, "box1", "link", "ur5", "wrist_3_link")


    rclpy.shutdown()
    exit(0)


if __name__ == "__main__":
    main()

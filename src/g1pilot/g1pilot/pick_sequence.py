#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import time
from rclpy.clock import Clock


WAIT_TARGET = 0
EXECUTING = 1
DONE = 2

class PickPlace(Node):
    def __init__(self):
        super().__init__("pick_place")
        
        self.create_subscription(
            PoseStamped,
            "/detected_object_pose",
            self.target_callback,
            10
        )

                # 右手机械臂 IK topic
        self.arm_pub = self.create_publisher(
            PoseStamped, "/g1pilot/hand_goal/left", 10
        )

        # Inspire 手（UI兼容 topic）
        self.hand_pub = self.create_publisher(
            String, "/g1pilot/dx3/hand_action/left", 10
        )
        self.state = WAIT_TARGET
        self.pose_A = None

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("Pick & Place Test (Inspire Hand) ready!")
    

    def target_callback(self, msg: PoseStamped):
        if self.state != WAIT_TARGET:
            return

        self.pose_A = (
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )

        self.state = EXECUTING
        self.get_logger().info("Pose A received and locked.")

    

 
    def send_pose(self, x, y, z, ox, oy, oz, ow):
        msg = PoseStamped()

        msg.header.frame_id = "pelvis"
        msg.header.stamp = Clock().now().to_msg()   # ⭐ 必须加这一行！

        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z

        msg.pose.orientation.x = ox
        msg.pose.orientation.y = oy
        msg.pose.orientation.z = oz
        msg.pose.orientation.w = ow

        self.get_logger().info(f"Moving to: {x}, {y}, {z}")
        self.arm_pub.publish(msg)


    def send_pose_interpolated(self, start_pose, end_pose, steps=10):
        """
        start_pose / end_pose: (x, y, z, ox, oy, oz, ow)
        steps: 生成多少个中间点（越多越平滑）
        """
        for i in range(1, steps + 1):
            t = i / steps
            x = start_pose[0] + t * (end_pose[0] - start_pose[0])
            y = start_pose[1] + t * (end_pose[1] - start_pose[1])
            z = start_pose[2] + t * (end_pose[2] - start_pose[2])
            ox = start_pose[3] + t * (end_pose[3] - start_pose[3])
            oy = start_pose[4] + t * (end_pose[4] - start_pose[4])
            oz = start_pose[5] + t * (end_pose[5] - start_pose[5])
            ow = start_pose[6] + t * (end_pose[6] - start_pose[6])

            self.send_pose(x, y, z, ox, oy, oz, ow)

    def hand(self, action):
        msg = String()
        msg.data = action
        self.get_logger().info(f"Hand: {action}")
        self.hand_pub.publish(msg)
        self.wait(1.0)
        
    def control_loop(self):
        if self.state != EXECUTING:
            return

        pose_A = self.pose_A
        pose_B = (
            0.2317, 0.1493, 0.1371,
            -0.0856, -0.0357, -0.2745, 0.9570
        )

        self.send_pose(*pose_A)
        self.wait(3.0)

        self.hand("close")
        self.wait(2.0)

        self.send_pose_interpolated(pose_A, pose_B, steps=10)
        self.wait(3.0)

        self.hand("open")

        self.get_logger().info("✔ Pick & Place finished")
        self.state = DONE
    


    def wait(self, seconds):
        end = self.get_clock().now().nanoseconds + int(seconds * 1e9)
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)



def main(args=None):
    rclpy.init(args=args)
    node = PickPlace()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()



if __name__ == "__main__":
    main()

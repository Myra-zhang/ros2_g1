#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import time
from rclpy.clock import Clock

from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

class PickPlace(Node):
    def __init__(self):
        super().__init__("pick_place")

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.arm_pub = self.create_publisher(
            PoseStamped,
            "/g1pilot/hand_goal/left",
            qos
        )
                # Inspire 手（UI兼容 topic）
        self.hand_pub = self.create_publisher(
            String, "/g1pilot/dx3/hand_action/left", 10
        )

        time.sleep(0.5)
        self.get_logger().info("Pick & Place Test (Inspire Hand) ready!")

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
        time.sleep(1.0)

    def run(self):


        pose_A = (
            0.2747436761856079,
            0.16320210695266724,
            0.10991621762514114,
            -0.4009774327278137,
            0.08814200013875961,
            -0.2586877644062042,
            0.8743737936019897
        ) #hand to ceiling
         
        # pose_A = (
        #     0.3014990687, 0.3008197844, 0.1329436898,
        #     0.0062605771, -0.1250627636, -0.0023669835, 0.9921262264
        # ) #yuan lai de shou xin chao ce mian de

        # pose_B = (
        #     0.2317192405, 0.1493073999, 0.1371431350,
        #     -0.0856563970, -0.0357839241, -0.2745230495, 0.9570891261
        # )

        pose_B= ( 0.2406536191701889,
                0.1443817913532257,
                0.0879141241312027,
                0.07432879507541656,
                -0.08907012641429901,
                -0.10483819246292114,
                0.9876998066902161
                )  #close to home position
        # Move to Pose A
        self.send_pose(*pose_A)
        time.sleep(4)

        # Hand close
        self.hand("close")
        time.sleep(2)

        # ★ 使用插值平滑过渡到 Pose B（不会被 Pilot 修正）
        self.send_pose_interpolated(pose_A, pose_B, steps=15)
        time.sleep(4)

        # Open hand
       # self.hand("open")

        self.get_logger().info("✔ 测试完成！")


def main(args=None):
    rclpy.init(args=args)
    node = PickPlace()
    time.sleep(1)
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

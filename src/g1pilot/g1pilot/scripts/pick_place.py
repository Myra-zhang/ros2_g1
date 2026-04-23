#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import time


class PickPlace(Node):
    def __init__(self):
        super().__init__("pick_place")

        # 右手机械臂 IK topic
        self.arm_pub = self.create_publisher(
            PoseStamped, "/g1pilot/hand_goal/left", 10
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
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z

        msg.pose.orientation.x = ox
        msg.pose.orientation.y = oy
        msg.pose.orientation.z = oz
        msg.pose.orientation.w = ow

        self.get_logger().info(f"Moving to: {x}, {y}, {z}")
        self.arm_pub.publish(msg)
        time.sleep(2.0)

    def hand(self, action):
        msg = String()
        msg.data = action
        self.get_logger().info(f"Hand: {action}")
        self.hand_pub.publish(msg)
        time.sleep(1.0)

    def run(self):

        self.get_logger().info("→ 移动到安全测试姿态（伸直胳膊）")

        # 使用你提供的安全姿态 Pose B
        # self.send_pose(
        #     0.4272167980670929,
        #     0.2627432346343994,
        #     0.19708579778671265,
        #     -0.3538980782032013,
        #     0.02869272418320179,
        #     0.012864331714808941,
        #     0.9347550868988037
        # )

        # 测试手动作
        self.get_logger().info("→ 张开手")
        self.hand("open")

        self.get_logger().info("→ 闭合手")
        self.hand("close")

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

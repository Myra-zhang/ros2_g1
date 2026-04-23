#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from geometry_msgs.msg import Twist
import time


class DualArmPickPlace(Node):
    def __init__(self):
        super().__init__("dual_arm_pick_place")

        # -----------------------------
        # 双手臂的 IK publisher
        # -----------------------------
        self.arm_pub_left = self.create_publisher(
            PoseStamped, "/g1pilot/hand_goal/left", 10
        )
        self.arm_pub_right = self.create_publisher(
            PoseStamped, "/g1pilot/hand_goal/right", 10
        )

        # -----------------------------
        # 双手抓取动作（DX3 / Inspire Hand）
        # -----------------------------
        self.hand_pub_left = self.create_publisher(
            String, "/g1pilot/dx3/hand_action/left", 10
        )
        self.hand_pub_right = self.create_publisher(
            String, "/g1pilot/dx3/hand_action/right", 10
        )

        # -----------------------------
        # 如需控制 index finger（可选）
        # -----------------------------
        self.index_left = self.create_publisher(
            String, "/g1pilot/inspire/finger/left/index", 10
        )
        self.index_right = self.create_publisher(
            String, "/g1pilot/inspire/finger/right/index", 10
        )

        # 走路控制（如果需要移动）
        self.cmd_pub = self.create_publisher(Twist, "/g1pilot/cmd_vel", 10)

        time.sleep(0.5)
        self.get_logger().info("🎉 Dual Arm PickPlace Ready!")

    # ----------------------------------------------------------
    # 可用于 left 或 right 的通用 send_pose
    # ----------------------------------------------------------
    def send_pose(self, side, x, y, z, ox, oy, oz, ow, duration=1.0):
        msg = PoseStamped()
        msg.header.frame_id = "pelvis"
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.x = ox
        msg.pose.orientation.y = oy
        msg.pose.orientation.z = oz
        msg.pose.orientation.w = ow

        if side == "left":
            self.arm_pub_left.publish(msg)
        else:
            self.arm_pub_right.publish(msg)

        self.get_logger().info(
            f"[{side.upper()} ARM] Move to x={x:.3f}, y={y:.3f}, z={z:.3f}"
        )
        time.sleep(duration)

    # ----------------------------------------------------------
    # 抓取动作
    # ----------------------------------------------------------
    def hand(self, side, action):
        msg = String()
        msg.data = action
        if side == "left":
            self.hand_pub_left.publish(msg)
        else:
            self.hand_pub_right.publish(msg)

        self.get_logger().info(f"[{side.upper()} HAND] {action}")
        time.sleep(0.8)

    # ----------------------------------------------------------
    # 手指动作（可选）
    # ----------------------------------------------------------
    def finger(self, side, action):
        msg = String()
        msg.data = action
        if side == "left":
            self.index_left.publish(msg)
        else:
            self.index_right.publish(msg)

        self.get_logger().info(f"[{side.upper()} INDEX] {action}")
        time.sleep(0.8)

    # ----------------------------------------------------------
    # 行走（可选）
    # ----------------------------------------------------------
    def walk(self, dist, speed=0.15):
        twist = Twist()
        twist.linear.x = speed if dist > 0 else -speed
        duration = abs(dist) / abs(speed)

        self.get_logger().info(f"Walking {dist} m...")
        start = time.time()
        while time.time() - start < duration:
            self.cmd_pub.publish(twist)
            time.sleep(0.1)

        self.cmd_pub.publish(Twist())
        self.get_logger().info("✔ Walking done.")

    # ----------------------------------------------------------
    # 示例动作（你可以替换成自己的序列）
    # ----------------------------------------------------------
    def run(self):

        self.get_logger().info("→ 双臂移动到起始姿态")

        # 左手 pose
        self.send_pose(
            "left",
            0.30, 0.17, 0.13,
            0.49, -0.03, 0.00, 0.86
        )

        # 右手 pose（例子）
        self.send_pose(
            "right",
            0.32, -0.15, 0.14,
            0.50, -0.10, -0.02, 0.86
        )

        self.get_logger().info("→ 双手张开")
        self.hand("left", "open")
        self.hand("right", "open")

        time.sleep(1)

        self.get_logger().info("→ 双手闭合")
        self.hand("left", "close")
        self.hand("right", "close")

        self.get_logger().info("✔ 双臂测试完成！")


def main(args=None):
    rclpy.init(args=args)
    node = DualArmPickPlace()
    time.sleep(1)
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import time
from geometry_msgs.msg import Twist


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
        
        self.index_pub = self.create_publisher(
            String, "/g1pilot/inspire/finger/left/index", 10
        )

        self.cmd_pub = self.create_publisher(
            Twist, "/g1pilot/cmd_vel", 10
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
    
    def extend_index(self):
        msg = String()
        msg.data = "open"
        self.get_logger().info("食指 → 伸出")
        self.index_pub.publish(msg)
        time.sleep(1.0)

    def retract_index(self):
        msg = String()
        msg.data = "close"
        self.get_logger().info("食指 → 收回")
        self.index_pub.publish(msg)
        time.sleep(1.0)

    def walk(self, dist, speed=0.15):
        """让机器人走 dist 米（+向前，-向后）"""
        twist = Twist()

        twist.linear.x = speed if dist > 0 else -speed
        duration = abs(dist) / abs(speed)

        self.get_logger().info(f"Walking {dist} m ...")

        start = time.time()
        while time.time() - start < duration:
            self.cmd_pub.publish(twist)
            time.sleep(0.1)

        # 停止
        self.cmd_pub.publish(Twist())
        self.get_logger().info("✔ Walking done.")

    def run(self):
        
        self.get_logger().info("→ 先前进 0.3 m ...")
        self.walk(0.3)

        self.get_logger().info("→ 移动到安全测试姿态（伸直胳膊）")

        # 使用你提供的安全姿态 Pose B
        self.send_pose(
            0.39899703761383876,0.14593044248829806,0.1752114175730044,0.5208542387613977,-0.25611728660799593,-0.01425674526999284,0.8141937992143817,
                )
        self.get_logger().info("→ turn over）")

      

        
        # 测试手动作
        self.get_logger().info("→ 张开手")
        self.hand("open")

        self.get_logger().info("→ 闭合手")
        self.hand("close")

        self.send_pose(0.4151478082790126,0.1107145104220967,0.14956816259768776,0.5584947181489165,-0.18169203952385157,-0.053105162650826446,0.8076208852383987,
        )

        self.send_pose(0.3967212468066601,0.10172059051434908,0.102351533771393,0.4909392790605992,-0.11253445355287892,-0.05242593169599051,0.8623028138217,
        )

        self.send_pose(0.3719944789979064,0.06142023234131916,0.1568337687471578,0.47967557484035583,-0.33242988492466297,-0.12672474340803716,0.8020863755972399,
        )

        self.send_pose(0.3580086377235026,0.03321222137869151,0.1220679947813444,0.4909648331512062,-0.30565422723926433,-0.18934304951057565,0.7935226749007316,
        )
        
        self.send_pose(0.34942205694912754,0.06075514394449393,0.08441187700697057,0.5097147861780752,-0.26430884374463515,-0.08775038674231014,0.814021831093238,
        )

        self.get_logger().info("→ 张开手")
        self.hand("open")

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

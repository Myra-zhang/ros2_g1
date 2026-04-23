#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from std_msgs.msg import String
from astroviz_interfaces.msg import MotorState, MotorStateList

# Unitree DDS interface
from unitree_sdk2py.core.channel import (
    ChannelFactoryInitialize,
    ChannelPublisher,
    ChannelSubscriber
)


from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmd_, MotorCmds_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorState_, MotorStates_


class InspireHandController(Node):
    def __init__(self):
        super().__init__("inspire_hand_controller")

        self.declare_parameter("interface", "eth0")
        interface = self.get_parameter("interface").get_parameter_value().string_value

        # DDS 初始化
        ChannelFactoryInitialize(0, interface)

        # Inspire Hand 的 DDS topic
        self.cmd_topic = "rt/inspire/cmd"
        self.state_topic = "rt/inspire/state"

        # DDS Publisher / Subscriber
        self.pub = ChannelPublisher(self.cmd_topic, MotorCmds_)
        self.pub.Init()

        self.sub = ChannelSubscriber(self.state_topic, MotorStates_)
        self.sub.Init(self.state_callback)

         # Finger states: 6 DOF
        self.q = [0.0] * 12
        # 手指动作（左手 + 右手）
        self.left_action = "open"
        self.right_action = "open"

        # UI 的 Hand Action topic（必须带 /）
        self.create_subscription(String,
                                 "/g1pilot/dx3/hand_action/left",
                                 self.left_callback,
                                 10)

        self.create_subscription(String,
                                 "/g1pilot/dx3/hand_action/right",
                                 self.right_callback,
                                 10)
        
        self.create_subscription(String,
                                "/g1pilot/inspire/finger/right/index",
                                self.right_index_callback,
                                10)
        
        self.create_subscription(String,
                                "/g1pilot/inspire/finger/left/index",
                                self.left_index_callback,
                                10)
     
        # 发布状态给 UI
        qos = QoSProfile(depth=10)
        self.state_pub = self.create_publisher(
            MotorStateList, "/g1pilot/inspire/motor_state", qos
        )

        self.timer = self.create_timer(0.03, self.publish_cmd)

        self.get_logger().info("Inspire Hand Controller Ready.")

    # -------------------------------
    #  UI → 左手
    # -------------------------------
    def left_callback(self, msg: String):
        if msg.data in ["open", "close"]:
            self.left_action = msg.data
            self.get_logger().info(f"LEFT HAND → {msg.data}")
            # 更新左手 6 DOF (编号 6-11)
            v = 1.0 if msg.data == "open" else 0.0
            for i in range(6, 12):
                self.q[i] = v
    # -------------------------------
    #  UI → 右手
    # -------------------------------
    def right_callback(self, msg: String):
        if msg.data in ["open", "close"]:
            self.right_action = msg.data
            self.get_logger().info(f"RIGHT HAND → {msg.data}")

           # 更新右手 6 DOF (编号 0-5)
            v = 1.0 if msg.data == "open" else 0.0
            for i in range(6):
                self.q[i] = v

    # -------------------------------
    # DDS → 手部状态
    # -------------------------------
    def state_callback(self, msg: MotorStates_):
        motor_list = MotorStateList()

        # msg.states 是一个 python list
        for i in range(len(msg.states)):
            st = MotorState()
            st.name = f"motor_{i}"
            st.position = float(msg.states[i].q)
            motor_list.motor_list.append(st)

        self.state_pub.publish(motor_list)

    #index finger
    def right_index_callback(self, msg: String):
        if msg.data == "open":
            # 让五指都先收拢，避免卡住
            for i in range(6):
                self.q[i] = 0.0

            # 食指编号是 3： pinky=0, ring=1, middle=2, index=3, thumb_bend=4, thumb_rotate=5
            self.q[3] = 1.0

            self.get_logger().info("INDEX → OPEN (other fingers closed)")

        elif msg.data == "close":
            # 回到正常的右手动作（open/close）
            base = 1.0 if self.right_action == "open" else 0.0
            for i in range(6):
                self.q[i] = base

            self.get_logger().info("INDEX → CLOSE (restore normal hand state)")
            
    def left_index_callback(self, msg: String):
        base_id = 6     # 左手 DOF 6–11
        finger_id = 9   # index = 9

        if msg.data == "open":
            for i in range(base_id, base_id+6):
                self.q[i] = 0.0
            self.q[finger_id] = 1.0
            self.get_logger().info("LEFT INDEX → OPEN")

        elif msg.data == "close":
            base = 1.0 if self.left_action == "open" else 0.0
            for i in range(base_id, base_id+6):
                self.q[i] = base
            self.get_logger().info("LEFT INDEX → CLOSE")

    # 生成 12 DOF 手指命令
    def make_cmd(self):
        cmd = MotorCmds_()
        motors = []

        # 根据 self.q 直接生成 12 DOF
        for i in range(12):
            m = MotorCmd_(
                mode=0,
                q=float(self.q[i]),
                dq=0.0,
                tau=0.0,
                kp=0.0,
                kd=0.0,
                reserve=[0, 0, 0]
            )
            motors.append(m)

        cmd.cmds = motors
        return cmd

    # -------------------------------
    # 定时发布 DDS 指令
    # -------------------------------
    def publish_cmd(self):
        cmd = self.make_cmd()
        self.pub.Write(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = InspireHandController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

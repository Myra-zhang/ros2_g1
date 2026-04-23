#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from PyQt5 import QtWidgets, QtCore

from g1pilot.utils.joints_names import (
    JOINT_LIMITS_RAD,
    RIGHT_JOINT_INDICES_LIST,
    LEFT_JOINT_INDICES_LIST,
    JOINT_NAMES_LEFT,
    JOINT_NAMES_RIGHT,
)
from g1pilot.utils.helpers import clamp_joint_vector

from g1pilot.utils.arm_gui import ArmGUI   # 直接复用你给我的组件 GUI


class ArmGUINode(Node):
    def __init__(self):
        super().__init__('arm_gui_node')
        self.current_q = [0.0] * 14
        # GUI 初始化
        self.app = QtWidgets.QApplication(sys.argv)

        # 定义左右手关节 ID
        joint_ids = LEFT_JOINT_INDICES_LIST + RIGHT_JOINT_INDICES_LIST
        joint_names = JOINT_NAMES_LEFT + JOINT_NAMES_RIGHT

        # 创建 GUI
        self.gui = ArmGUI(
            title="G1 Arm Joint Controller",
            joint_ids=joint_ids,
            joint_names=joint_names,
            get_initial_q_radians_callable=self._get_initial_joint_state
        )
        self.gui.valuesChanged.connect(self._on_gui_values_changed)
        self.gui.show()

        # 订阅 joint_states
        self.joint_state_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_state_cb,
            10
        )

        # 发布 joint commands
        self.pub_joint_cmd = self.create_publisher(
            Float64MultiArray,
            "/arm_controller/joint_commands",
            10
        )

        self.current_q = None
        self.timer = self.create_timer(0.02, self._spin_qt)  # 50Hz

        self.get_logger().info("Arm GUI Node started. Ready to control the robot.")

    # ---------------- GUI 读取初始值 ----------------
    def _get_initial_joint_state(self):
        return self.current_q

    # ---------------- JointState 回调 ----------------
    def _joint_state_cb(self, msg: JointState):
        # 提取前 14 个上肢关节
        if len(msg.position) < 30:
            return

        left = [msg.position[i] for i in LEFT_JOINT_INDICES_LIST]
        right = [msg.position[i] for i in RIGHT_JOINT_INDICES_LIST]

        self.current_q = left + right

        # 更新 GUI 滑条
        self.gui.update_from_robot_pose(self.current_q)

    # ---------------- GUI 改变 slider 时发布 ----------------
    def _on_gui_values_changed(self, q_rad_list):
        msg = Float64MultiArray()
        msg.data = q_rad_list
        self.pub_joint_cmd.publish(msg)

    # ---------------- Qt 主循环 ----------------
    def _spin_qt(self):
        self.app.processEvents()


def main(args=None):
    rclpy.init(args=args)

    node = ArmGUINode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

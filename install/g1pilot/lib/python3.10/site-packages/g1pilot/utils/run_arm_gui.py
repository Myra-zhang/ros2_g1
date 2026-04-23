#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from PyQt5.QtWidgets import QApplication

# 导入你找到的 GUI 组件
from g1pilot.utils.arm_gui import ArmGUI
from g1pilot.utils.window_style import DarkStyle

from std_msgs.msg import Float64MultiArray

class ArmGuiNode(Node):
    def __init__(self):
        super().__init__("arm_gui_node")

        # 发布 joint command 的 topic
        self.pub = self.create_publisher(Float64MultiArray, "/g1pilot/joint_cmd", 10)

        # 启动 Qt 应用
        self.app = QApplication(sys.argv)
        DarkStyle(self.app)

        # 创建 GUI（14 个 G1 上肢 DOF）
        self.gui = ArmGUI(
            title="G1 Joint Controller",
            joint_ids=list(range(14)),
            joint_names=[f"joint_{i}" for i in range(14)],
            get_initial_q_radians_callable=lambda: [0.0]*14
        )

        # slider 动了 → 发 ROS 消息
        self.gui.valuesChanged.connect(self.send_joint_cmd)
        self.gui.show()

        # 开始 GUI 主循环
        sys.exit(self.app.exec())

    def send_joint_cmd(self, q_rad):
        msg = Float64MultiArray()
        msg.data = q_rad
        self.pub.publish(msg)

def main():
    rclpy.init()
    ArmGuiNode()  # 注意：Qt 进入阻塞，不需要 spin()
    rclpy.shutdown()

if __name__ == "__main__":
    main()

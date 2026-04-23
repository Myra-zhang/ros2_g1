#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import csv
import numpy as np
import rclpy
from rclpy.node import Node
import pinocchio as pin

from g1pilot.utils.ik_solver import G1IKSolver
from g1pilot.utils.joints_names import (
    LEFT_JOINT_INDICES_LIST,
    RIGHT_JOINT_INDICES_LIST,
    JOINT_NAMES_ROS,
)

class FKExtractor(Node):
    def __init__(self):
        super().__init__("fk_extractor")

        # 正确初始化 —— 不能传 use_left,use_right,use_waist
        self.ik = G1IKSolver()

        self.model = self.ik.model
        self.data = self.ik.data

        # frame 名称
        self.left_frame = "left_hand_point_contact"
        self.right_frame = "right_hand_point_contact"

        # 获取 frame ID
        self.fid_left = self.model.getFrameId(self.left_frame)
        self.fid_right = self.model.getFrameId(self.right_frame)

        self.get_logger().info("G1 IK Solver loaded. Ready for FK extraction.")

    def fk(self, qpos, left=True):
        """使用 Pinocchio 做 FK，返回末端位姿"""
        q = pin.neutral(self.model)

        indices = LEFT_JOINT_INDICES_LIST if left else RIGHT_JOINT_INDICES_LIST
        frame_id = self.fid_left if left else self.fid_right

        # 将 7DOF 写入 29DOF 的全身模型
        for qi, jid in zip(qpos, indices):
            joint_name = JOINT_NAMES_ROS[jid]
            q_index = self.ik._name_to_q_index[joint_name]
            q[q_index] = qi

        # FK
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)

        pose = self.data.oMf[frame_id]
        pos = pose.translation
        quat = pin.Quaternion(pose.rotation)

        return pos, quat.coeffs()  # (x,y,z,qx,qy,qz,qw)

    def process_json(self, json_path, out_csv):
        with open(json_path, "r") as f:
            raw = json.load(f)

        # YOUR JSON FORMAT:
        # { "info":..., "text":..., "data": [ {states:{...}}, {...} ] }
        samples = raw["data"]

        rows = []
        frame = 0

        for s in samples:
            frame += 1

            # Left arm FK
            left_q = s["states"]["left_arm"]["qpos"]
            pos, quat = self.fk(left_q, left=True)
            rows.append([frame, "left", *pos, *quat])

            # Right arm FK
            right_q = s["states"]["right_arm"]["qpos"]
            pos, quat = self.fk(right_q, left=False)
            rows.append([frame, "right", *pos, *quat])

        # Save CSV
        with open(out_csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["frame","hand","x","y","z","qx","qy","qz","qw"])
            w.writerows(rows)

        self.get_logger().info(f"✔ Saved CSV: {out_csv}")

def main(args=None):
    rclpy.init(args=args)
    node = FKExtractor()

    node.process_json(
        "/ros2_ws/src/g1pilot/g1pilot/utils/data2.json",
        "/ros2_ws/src/g1pilot/g1pilot/utils/output_states_fk2.csv"
    )

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()

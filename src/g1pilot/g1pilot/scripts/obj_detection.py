#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import numpy as np
import cv2

from sensor_msgs.msg import Image

from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import PointStamped
from geometry_msgs.msg import PoseStamped
import tf2_ros
import tf2_geometry_msgs
import rclpy.duration

def image_msg_to_cv2(msg: Image):
    """Convert ROS Image (RGB/BGR) to OpenCV image without cv_bridge"""
    if msg.encoding not in ['rgb8', 'bgr8']:
        raise RuntimeError(f'Unsupported image encoding: {msg.encoding}')

    img = np.frombuffer(msg.data, dtype=np.uint8)
    img = img.reshape((msg.height, msg.width, 3))

    # OpenCV uses BGR
    if msg.encoding == 'rgb8':
        img = img[:, :, ::-1]

    return img


def depth_msg_to_numpy(msg: Image):
    """Convert ROS depth Image to numpy array in meters"""
    if msg.encoding != '16UC1':
        raise RuntimeError(f'Unsupported depth encoding: {msg.encoding}')

    depth = np.frombuffer(msg.data, dtype=np.uint16)
    depth = depth.reshape((msg.height, msg.width))

    # RealSense depth is in millimeters
    depth_m = depth.astype(np.float32) / 1000.0
    return depth_m


class BlueObjectDetector(Node):

    def __init__(self):
        super().__init__('blue_object_detector')

        self.color_img = None
        self.depth_img = None
           # camera intrinsics
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.target_locked = False
        self.locked_pelvis_point = None


        self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',
            self.color_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Image,
            '/camera/camera/depth/image_rect_raw',
            self.depth_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            CameraInfo,
            '/camera/camera/color/camera_info',
            self.camera_info_callback,
            10
        )
        
        self.pose_pub = self.create_publisher(
            PoseStamped,
            "/detected_object_pose",
            10
        )
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)


        self.get_logger().info('Blue Object Detector started (NO cv_bridge)')

    def color_callback(self, msg: Image):
        try:
            self.color_img = image_msg_to_cv2(msg)
            self.process()
        except Exception as e:
            self.get_logger().error(str(e))

    def depth_callback(self, msg: Image):
        try:
            self.depth_img = depth_msg_to_numpy(msg)
        except Exception as e:
            self.get_logger().error(str(e))

    def camera_info_callback(self, msg: CameraInfo):
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]


    def pixel_to_camera(self, u, v, depth):
        if None in (self.fx, self.fy, self.cx, self.cy):
            return None

        Zc = depth
        Xc = (u - self.cx) * Zc / self.fx
        Yc = (v - self.cy) * Zc / self.fy

        return Xc, Yc, Zc

    def camera_to_pelvis(self, Xc, Yc, Zc):
        pt_cam = PointStamped()
        pt_cam.header.stamp = rclpy.time.Time().to_msg()

        pt_cam.header.frame_id = 'camera_color_optical_frame'

        pt_cam.point.x = Xc
        pt_cam.point.y = Yc
        pt_cam.point.z = Zc

        try:
            pt_pelvis = self.tf_buffer.transform(
                pt_cam,
                'pelvis',
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
            return pt_pelvis.point
        except Exception as e:
            self.get_logger().warn(f'TF transform failed: {e}')
            return None

    def process(self):
        if self.color_img is None or self.depth_img is None:
            return

        hsv = cv2.cvtColor(self.color_img, cv2.COLOR_BGR2HSV)

        # # 蓝色 HSV 阈值（可调）
        # lower_blue = np.array([100, 120, 70])
        # upper_blue = np.array([130, 255, 255])

        # mask = cv2.inRange(hsv, lower_blue, upper_blue)
        
        # 红色 HSV 阈值（两段）
        lower_red1 = np.array([0, 120, 70])
        upper_red1 = np.array([10, 255, 255])

        lower_red2 = np.array([170, 120, 70])
        upper_red2 = np.array([180, 255, 255])

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)

        mask = mask1 | mask2  # 合并两段红色

        # 去噪
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        vis = self.color_img.copy()

        if len(contours) == 0:
            cv2.imshow('Blue Detection', vis)
            cv2.waitKey(1)
            return

        largest = max(contours, key=cv2.contourArea)

        if cv2.contourArea(largest) < 500:
            cv2.imshow('Blue Detection', vis)
            cv2.waitKey(1)
            return

        M = cv2.moments(largest)
        if M['m00'] == 0:
            return

        u = int(M['m10'] / M['m00'])
        v = int(M['m01'] / M['m00'])

        h, w = self.depth_img.shape
        u0, v0 = max(u - 2, 0), max(v - 2, 0)
        u1, v1 = min(u + 2, w - 1), min(v + 2, h - 1)

        depth_region = self.depth_img[v0:v1 + 1, u0:u1 + 1]
        depth_m = float(np.nanmean(depth_region))

        self.get_logger().info(
            f'Blue object at pixel (u={u}, v={v}), depth={depth_m:.3f} m'
        )

        cam_point = self.pixel_to_camera(u, v, depth_m)
        if cam_point is None:
            return

        Xc, Yc, Zc = cam_point

        self.get_logger().info(
            f'Camera frame: X={Xc:.3f}, Y={Yc:.3f}, Z={Zc:.3f}'
        )
        
        pelvis_point = self.camera_to_pelvis(Xc, Yc, Zc)
        if pelvis_point is None:
            return
        
        if self.target_locked:
            return   # 已经锁过，不再更新

        self.target_locked = True
        self.locked_pelvis_point = pelvis_point
        self.get_logger().info(
            f"🎯 Target locked at pelvis: "
            f"X={pelvis_point.x:.3f}, "
            f"Y={pelvis_point.y:.3f}, "
            f"Z={pelvis_point.z:.3f}"
        )

        cv2.circle(vis, (u, v), 6, (0, 0, 255), -1)
        cv2.putText(
            vis,
            f'{depth_m:.2f} m',
            (u + 10, v),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 0, 255),
            2
        )

        cv2.imshow('Blue Detection', vis)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = BlueObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

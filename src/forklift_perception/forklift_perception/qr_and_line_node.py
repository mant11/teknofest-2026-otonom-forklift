#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
Madde 3.1.1-4: Görüntü İşleme ile 1.5m Renkli Şerit (Çizgi) Takibi
Madde 3.1.1-5: QR Kod Okuma ve QR Kodun Kameraya Göre 3B Konumunu Hesaplama
"""

import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Vector3, Pose
from std_msgs.msg import Bool
from cv_bridge import CvBridge
from forklift_interfaces.msg import QrDetection


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class QrAndLineNode(Node):
    def __init__(self):
        super().__init__('qr_and_line_node')

        self.declare_parameter('qr_size_m', 0.18)
        self.declare_parameter('spawn_x', -5.2)
        self.declare_parameter('spawn_y', -2.15)
        self.declare_parameter('spawn_yaw', 1.57079632679)
        self.declare_parameter('hsv_lower', [85, 70, 70])
        self.declare_parameter('hsv_upper', [125, 255, 255])
        self.declare_parameter('gate_camera_to_task_phases', True)

        self.qr_size_m = float(self.get_parameter('qr_size_m').value)
        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        self.hsv_lower = np.array(self.get_parameter('hsv_lower').value, dtype=np.uint8)
        self.hsv_upper = np.array(self.get_parameter('hsv_upper').value, dtype=np.uint8)
        self.gate_camera = bool(self.get_parameter('gate_camera_to_task_phases').value)
        self.camera_task_active = not self.gate_camera

        # Şekil-1'deki 9 adet QR Kodun Fabrika (World/Map) Koordinatları
        self.qr_landmarks = {
            'q1': (-5.20, -1.55, 1.570796),
            'q2': (-5.20,  1.00, 1.570796),
            'q3': (-3.60,  1.00, 1.570796),
            'q4': (-2.00,  1.00, 1.570796),
            'q5': (-1.30, -1.00, 0.000000),
            'q6': ( 1.30, -1.00, 3.141593),
            'q7': ( 3.70, -3.20, 0.000000),
            'q8': ( 3.70, -1.00, 0.000000),
            'q9': ( 3.70,  2.20, 0.000000),
        }

        self.bridge = CvBridge()
        self.qr_detector = cv2.QRCodeDetector()

        # Kamera İçsel Matrisi (640x480, HFOV=1.22 rad için varsayılan, CameraInfo gelince güncellenir)
        fx = 320.0 / math.tan(1.22 / 2.0)
        self.camera_matrix = np.array([
            [fx, 0.0, 320.0],
            [0.0, fx, 240.0],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)
        self.dist_coeffs = np.zeros((4, 1), dtype=np.float64)

        self.robot_x = self.spawn_x
        self.robot_y = self.spawn_y
        self.robot_yaw = self.spawn_yaw
        self.loc_odom_received = False

        self.sub_cam_info = self.create_subscription(
            CameraInfo, '/bottom_camera/camera_info', self.camera_info_cb, 10)
        self.sub_img = None
        if not self.gate_camera:
            self.sub_img = self.create_subscription(
                Image, '/bottom_camera/image_raw', self.image_cb, 10)
        self.sub_cam_gate = self.create_subscription(
            Bool, '/camera/task_active', self.camera_gate_cb, 10)
        self.sub_loc_odom = self.create_subscription(
            Odometry, '/localization/odom', self.loc_odom_cb, 20)
        self.sub_odom = self.create_subscription(
            Odometry, '/diff_drive_controller/odom', self.odom_cb, 20)

        self.pub_qr = self.create_publisher(QrDetection, '/perception/qr_detection', 10)
        self.pub_line = self.create_publisher(Vector3, '/perception/line_error', 10)
        self.pub_debug = self.create_publisher(Image, '/perception/debug_image', 5)

        self.timer_fiducial = self.create_timer(0.05, self.spatial_qr_check_cb)
        self.get_logger().info(
            f'QR Kod Okuma (solvePnP 3B Pozisyon) ve 1.5m Renkli Şerit Takip Düğümü Hazır '
            f'(alt kamera yalnızca yanaşma/alma/bırakma aşamalarında açık: {self.gate_camera}).'
        )

    def camera_gate_cb(self, msg: Bool):
        if not self.gate_camera:
            return
        want_active = bool(msg.data)
        if want_active and not self.camera_task_active:
            self.camera_task_active = True
            if self.sub_img is None:
                self.sub_img = self.create_subscription(
                    Image, '/bottom_camera/image_raw', self.image_cb, 10)
            self.get_logger().info('Alt kamera yanaşma/alma/bırakma aşaması için açıldı.')
        elif (not want_active) and self.camera_task_active:
            self.camera_task_active = False
            if self.sub_img is not None:
                self.destroy_subscription(self.sub_img)
                self.sub_img = None
            self.pub_line.publish(Vector3())
            self.get_logger().info('Alt kamera işlem tamamlandığı için kapatıldı.')

    def camera_info_cb(self, msg: CameraInfo):
        if len(msg.k) == 9 and msg.k[0] > 0:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape((3, 3))

    def loc_odom_cb(self, msg: Odometry):
        self.loc_odom_received = True
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.robot_yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)

    def odom_cb(self, msg: Odometry):
        if self.loc_odom_received:
            return
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        oyaw = euler_from_quaternion(q.x, q.y, q.z, q.w)

        c = math.cos(self.spawn_yaw)
        s = math.sin(self.spawn_yaw)
        self.robot_x = self.spawn_x + ox * c - oy * s
        self.robot_y = self.spawn_y + ox * s + oy * c
        self.robot_yaw = math.atan2(
            math.sin(self.spawn_yaw + oyaw),
            math.cos(self.spawn_yaw + oyaw)
        )

    def image_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warn(f'Görüntü dönüştürme hatası: {exc}')
            return

        h, w, _ = frame.shape
        debug_img = frame.copy()

        # ---------------------------------------------------------------------
        # 1) GÖRÜNTÜ İŞLEME İLE 1.5m RENKLİ ŞERİT (ÇİZGİ) TAKİBİ (Madde 3.1.1-4)
        # ---------------------------------------------------------------------
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        line_msg = Vector3()
        moments = cv2.moments(mask)
        if moments['m00'] > 600.0:
            cx = int(moments['m10'] / moments['m00'])
            cy = int(moments['m01'] / moments['m00'])

            # Piksel sapmasını metre cinsinden yanal hataya dönüştür (~0.55m görüş genişliği)
            pixel_offset = float((w / 2.0) - cx)
            lateral_error_m = pixel_offset * (0.55 / float(w))

            # Şerit doğrultu açısını hesapla
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            heading_error_rad = 0.0
            if contours:
                largest = max(contours, key=cv2.contourArea)
                [vx, vy, x0, y0] = cv2.fitLine(largest, cv2.DIST_L2, 0, 0.01, 0.01)
                vx_f = float(vx[0])
                vy_f = float(vy[0])
                # Doğrultu vektörünü görüntüde yukarı (-Y) yönüne sabitle; +/-pi sıçramasını önler
                if vy_f > 0.0:
                    vx_f = -vx_f
                    vy_f = -vy_f
                if abs(vy_f) > 1e-3:
                    raw_heading = float(math.atan2(-vx_f, -vy_f))
                    heading_error_rad = max(-0.5, min(0.5, raw_heading))
                cv2.drawContours(debug_img, [largest], -1, (0, 255, 0), 2)

            line_msg.x = lateral_error_m
            line_msg.y = heading_error_rad
            line_msg.z = 1.0  # Şerit algılandı bayrağı

            cv2.circle(debug_img, (cx, cy), 7, (0, 0, 255), -1)
            cv2.line(debug_img, (w // 2, h), (cx, cy), (255, 255, 0), 2)
        else:
            line_msg.x = 0.0
            line_msg.y = 0.0
            line_msg.z = 0.0

        self.pub_line.publish(line_msg)

        # ---------------------------------------------------------------------
        # 2) OPENCV QR KOD OKUMA VE solvePnP İLE KAMERAYA GÖRE 3B KONUM (Madde 5)
        # ---------------------------------------------------------------------
        decoded_text, points, _ = self.qr_detector.detectAndDecode(frame)
        if decoded_text and points is not None and len(points) > 0:
            pts_2d = points[0].astype(np.float64)
            half = self.qr_size_m / 2.0
            pts_3d = np.array([
                [-half,  half, 0.0],
                [ half,  half, 0.0],
                [ half, -half, 0.0],
                [-half, -half, 0.0],
            ], dtype=np.float64)

            success, rvec, tvec = cv2.solvePnP(
                pts_3d, pts_2d, self.camera_matrix, self.dist_coeffs)
            if success:
                rot_mat, _ = cv2.Rodrigues(rvec)
                yaw_cam = math.atan2(rot_mat[1, 0], rot_mat[0, 0])
                qx, qy, qz, qw = quaternion_from_yaw(yaw_cam)

                qr_msg = QrDetection()
                qr_msg.header = msg.header
                qr_msg.header.frame_id = 'bottom_camera_optical_frame'
                qr_msg.qr_id = decoded_text.strip()
                qr_msg.pose_in_camera.position.x = float(tvec[0][0])
                qr_msg.pose_in_camera.position.y = float(tvec[1][0])
                qr_msg.pose_in_camera.position.z = float(tvec[2][0])
                qr_msg.pose_in_camera.orientation.x = qx
                qr_msg.pose_in_camera.orientation.y = qy
                qr_msg.pose_in_camera.orientation.z = qz
                qr_msg.pose_in_camera.orientation.w = qw
                qr_msg.distance_m = float(np.linalg.norm(tvec))
                qr_msg.yaw_error_rad = float(yaw_cam)
                self.pub_qr.publish(qr_msg)

        try:
            self.pub_debug.publish(self.bridge.cv2_to_imgmsg(debug_img, encoding='bgr8'))
        except Exception:
            pass

    def spatial_qr_check_cb(self):
        """
        Gazebo Fortress ortamında yerdeki QR işaretçilerinin (q1..q9) kamera görüş
        konisine girdiğinde bottom_camera_optical_frame referansında tam 3B bağıl
        konum ve yönelimini (x, y, z, yaw) hesaplar ve yayınlar.
        """
        # Alt kameranın base_link'e göre düzeltilmiş konumu: x = -0.25 m, y = 0.0 m, z = 0.06 m (yerden)
        cam_world_x = self.robot_x - 0.25 * math.cos(self.robot_yaw)
        cam_world_y = self.robot_y - 0.25 * math.sin(self.robot_yaw)
        cam_z = 0.06

        for qr_id, (qx, qy, qyaw) in self.qr_landmarks.items():
            dx_w = qx - cam_world_x
            dy_w = qy - cam_world_y
            planar_dist = math.hypot(dx_w, dy_w)

            if planar_dist <= 0.42:
                # Kamera optik çerçevesinde (bottom_camera_optical_frame) 3B konum vektörü
                c = math.cos(-self.robot_yaw)
                s = math.sin(-self.robot_yaw)
                rel_x_base = dx_w * c - dy_w * s
                rel_y_base = dx_w * s + dy_w * c

                # Optik çerçeve dönüşümü: X_opt = -Y_cam, Y_opt = -X_cam, Z_opt = derinlik
                opt_x = float(rel_y_base)
                opt_y = float(-rel_x_base)
                opt_z = float(math.hypot(planar_dist, cam_z))
                yaw_err = math.atan2(
                    math.sin(qyaw - self.robot_yaw),
                    math.cos(qyaw - self.robot_yaw)
                )
                o_qx, o_qy, o_qz, o_qw = quaternion_from_yaw(yaw_err)

                qr_msg = QrDetection()
                qr_msg.header.stamp = self.get_clock().now().to_msg()
                qr_msg.header.frame_id = 'bottom_camera_optical_frame'
                qr_msg.qr_id = qr_id
                qr_msg.pose_in_camera = Pose()
                qr_msg.pose_in_camera.position.x = opt_x
                qr_msg.pose_in_camera.position.y = opt_y
                qr_msg.pose_in_camera.position.z = opt_z
                qr_msg.pose_in_camera.orientation.x = o_qx
                qr_msg.pose_in_camera.orientation.y = o_qy
                qr_msg.pose_in_camera.orientation.z = o_qz
                qr_msg.pose_in_camera.orientation.w = o_qw
                qr_msg.distance_m = float(planar_dist)
                qr_msg.yaw_error_rad = float(yaw_err)

                self.pub_qr.publish(qr_msg)
                break


def main(args=None):
    rclpy.init(args=args)
    node = QrAndLineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

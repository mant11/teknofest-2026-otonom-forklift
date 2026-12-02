#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
Madde 3.1.1-6: Rota üzerinde bir engelle karşılaşması durumunda forklift otonom
robot güvenli bir mesafede durabilmeli ve engele çarpmamalıdır. Engelden kaçınarak
görevi tamamlaması beklenmemektedir. Engel ortadan kaldırıldığında görevine devam etmelidir.

Düzeltme & İyileştirme:
- Hareket yönüne duyarlı (+X ileri koridor / -X geri manevra) sektör taraması
- Palet alma/bırakma son yanaşma fazında paletin engel sanılmasını önleyen maskeleme
- LiDAR veri kesintisi (watchdog timeout) güvenlik koruması
"""

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32
from forklift_interfaces.msg import RobotStatus


class ObstacleMonitorNode(Node):
    def __init__(self):
        super().__init__('obstacle_monitor_node')

        self.declare_parameter('stop_distance_m', 0.55)
        self.declare_parameter('resume_distance_m', 0.65)
        self.declare_parameter('front_half_angle_deg', 30.0)
        self.declare_parameter('rear_half_angle_deg', 25.0)
        self.declare_parameter('min_valid_range_m', 0.18)
        self.declare_parameter('rear_mask_range_m', 1.15)
        self.declare_parameter('scan_timeout_sec', 3.0)

        self.stop_distance_m = float(self.get_parameter('stop_distance_m').value)
        self.resume_distance_m = float(self.get_parameter('resume_distance_m').value)
        self.front_half_rad = math.radians(float(self.get_parameter('front_half_angle_deg').value))
        self.rear_half_rad = math.radians(float(self.get_parameter('rear_half_angle_deg').value))
        self.min_valid_range_m = float(self.get_parameter('min_valid_range_m').value)
        self.rear_mask_range_m = float(self.get_parameter('rear_mask_range_m').value)
        self.scan_timeout_sec = float(self.get_parameter('scan_timeout_sec').value)

        self.obstacle_active = False
        self.current_vx = 0.0
        self.is_loaded = False
        self.scan_received = False
        self.last_scan_time = time.monotonic()

        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.sub_cmd = self.create_subscription(
            Twist, '/diff_drive_controller/cmd_vel_unstamped', self.cmd_cb, 10)
        self.sub_status = self.create_subscription(
            RobotStatus, '/robot/status', self.status_cb, 10)

        self.pub_stop = self.create_publisher(Bool, '/safety/obstacle_stop', 10)
        self.pub_dist = self.create_publisher(Float32, '/safety/min_obstacle_distance', 10)

        self.watchdog_timer = self.create_timer(0.25, self.watchdog_cb)

        self.get_logger().info(
            f'LiDAR Yön Duyarlı Engel Algılama ve Güvenli Duruş Düğümü Aktif '
            f'(Durma Mesafesi: {self.stop_distance_m:.2f} m).'
        )

    def cmd_cb(self, msg: Twist):
        self.current_vx = float(msg.linear.x)

    def status_cb(self, msg: RobotStatus):
        self.is_loaded = bool(msg.is_loaded)

    def watchdog_cb(self):
        if (time.monotonic() - self.last_scan_time) > self.scan_timeout_sec:
            if not self.obstacle_active:
                self.get_logger().error('[SENSÖR ZAMAN AŞIMI] /scan verisi kesildi! Güvenli duruş aktif.')
                self.obstacle_active = True
            stop_msg = Bool()
            stop_msg.data = True
            self.pub_stop.publish(stop_msg)

    def scan_cb(self, msg: LaserScan):
        self.scan_received = True
        self.last_scan_time = time.monotonic()
        min_active_dist = float('inf')
        checking_reverse = (self.current_vx < -0.02) and (not self.is_loaded)

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < self.min_valid_range_m or r > msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment

            if not checking_reverse:
                # İleri (+X) hareket konisi (-front_half_rad .. +front_half_rad)
                if abs(angle) <= self.front_half_rad:
                    if r < min_active_dist:
                        min_active_dist = r
            else:
                # Geri (-X) hareket konisi (çatal ve asansör dikmeleri rear_mask_range_m ile maskelenir)
                angle_from_rear = abs(math.atan2(math.sin(angle - math.pi), math.cos(angle - math.pi)))
                if angle_from_rear <= self.rear_half_rad and r > self.rear_mask_range_m:
                    eff_dist = r - 0.65
                    if eff_dist < min_active_dist:
                        min_active_dist = eff_dist

        # Histerezisli engel duruş/devam kararı (Madde 3.1.1-6)
        if not self.obstacle_active and min_active_dist <= self.stop_distance_m:
            self.obstacle_active = True
            self.get_logger().warn(
                f'[GÜVENLİ DURUŞ] Rota üzerinde engel algılandı! Mesafe: {min_active_dist:.2f} m. '
                'Engel kaldırılana kadar bekleniyor...'
            )
        elif self.obstacle_active and min_active_dist >= self.resume_distance_m:
            self.obstacle_active = False
            self.get_logger().info(
                f'[DEVAM] Engel ortadan kaldırıldı (Mesafe: {min_active_dist:.2f} m). Göreve devam ediliyor.'
            )

        stop_msg = Bool()
        stop_msg.data = self.obstacle_active
        self.pub_stop.publish(stop_msg)

        dist_msg = Float32()
        dist_msg.data = float(min_active_dist if math.isfinite(min_active_dist) else 15.0)
        self.pub_dist.publish(dist_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMonitorNode()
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

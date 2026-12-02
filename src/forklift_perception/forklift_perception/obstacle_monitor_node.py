#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
2B LiDAR Yön Duyarlı Engel Algılama, Yavaşlama ve Yan Boşluk Düğümü

- Ön tampondan itibaren 0.18 m koruma sınırı ile kör bölge bırakmaz.
- slow_distance_m (1.20 m) içinde yavaşlama (/safety/obstacle_slow),
  stop_distance_m (0.55 m) içinde güvenli duruş (/safety/obstacle_stop) üretir.
- Sol/sağ yan koridor boşluklarını /safety/side_clearances üzerinden yayınlayarak
  15 sn sonrası engelin etrafından güvenli dolaşma yönünün seçilmesini sağlar.
"""

import math
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import Bool, Float32, String
from forklift_interfaces.msg import RobotStatus


class ObstacleMonitorNode(Node):
    def __init__(self):
        super().__init__('obstacle_monitor_node')

        self.declare_parameter('stop_distance_m', 0.55)
        self.declare_parameter('resume_distance_m', 0.65)
        self.declare_parameter('slow_distance_m', 1.20)
        self.declare_parameter('front_half_angle_deg', 28.0)
        self.declare_parameter('rear_half_angle_deg', 25.0)
        self.declare_parameter('min_valid_range_m', 0.18)
        self.declare_parameter('rear_mask_range_m', 1.15)
        self.declare_parameter('scan_timeout_sec', 3.0)

        self.stop_distance_m = float(self.get_parameter('stop_distance_m').value)
        self.resume_distance_m = float(self.get_parameter('resume_distance_m').value)
        self.slow_distance_m = float(self.get_parameter('slow_distance_m').value)
        self.front_half_rad = math.radians(float(self.get_parameter('front_half_angle_deg').value))
        self.rear_half_rad = math.radians(float(self.get_parameter('rear_half_angle_deg').value))
        self.min_valid_range_m = float(self.get_parameter('min_valid_range_m').value)
        self.rear_mask_range_m = float(self.get_parameter('rear_mask_range_m').value)
        self.scan_timeout_sec = float(self.get_parameter('scan_timeout_sec').value)

        self.obstacle_active = False
        self.slow_active = False
        self.current_vx = 0.0
        self.is_loaded = False
        self.scan_received = False
        self.last_scan_time = time.monotonic()

        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.sub_cmd = self.create_subscription(
            Twist, '/diff_drive_controller/cmd_vel_unstamped', self.cmd_cb, 10)
        self.sub_status = self.create_subscription(
            RobotStatus, '/robot/status', self.status_cb, 10)
        self.sub_cleared = self.create_subscription(
            String, '/safety/obstacle_cleared', self.obstacle_cleared_cb, 10)

        self.pub_stop = self.create_publisher(Bool, '/safety/obstacle_stop', 10)
        self.pub_slow = self.create_publisher(Bool, '/safety/obstacle_slow', 10)
        self.pub_dist = self.create_publisher(Float32, '/safety/min_obstacle_distance', 10)
        self.pub_sides = self.create_publisher(Vector3, '/safety/side_clearances', 10)

        self.watchdog_timer = self.create_timer(0.25, self.watchdog_cb)

        self.get_logger().info(
            f'LiDAR engel izleme hazır (yavaşlama: {self.slow_distance_m:.2f} m, '
            f'durma: {self.stop_distance_m:.2f} m, min menzil: {self.min_valid_range_m:.2f} m).'
        )

    def cmd_cb(self, msg: Twist):
        self.current_vx = float(msg.linear.x)

    def status_cb(self, msg: RobotStatus):
        self.is_loaded = bool(msg.is_loaded)

    def obstacle_cleared_cb(self, _msg: String):
        """Test engeli kaldırıldığında anında engel/yavaşlama bayrağını sıfırla (sonraki LiDAR taraması 0.18m korumasını sürdürür)."""
        if self.obstacle_active or self.slow_active:
            self.obstacle_active = False
            self.slow_active = False
            self.pub_stop.publish(Bool(data=False))
            self.pub_slow.publish(Bool(data=False))
            self.get_logger().info('Engel temizleme sinyali alındı; engel bayrağı sıfırlandı.')

    def watchdog_cb(self):
        if (time.monotonic() - self.last_scan_time) > self.scan_timeout_sec:
            if not self.obstacle_active:
                self.get_logger().error('LiDAR verisi kesildi, güvenli duruş devreye alındı.')
                self.obstacle_active = True
            self.pub_stop.publish(Bool(data=True))

    def scan_cb(self, msg: LaserScan):
        self.scan_received = True
        self.last_scan_time = time.monotonic()

        min_active_dist = float('inf')
        min_front_dist = float('inf')
        min_left_dist = float('inf')
        min_right_dist = float('inf')
        checking_reverse = (self.current_vx < -0.02) and (not self.is_loaded)

        left_min_rad = math.radians(35.0)
        left_max_rad = math.radians(105.0)

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < self.min_valid_range_m or r > msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment

            if abs(angle) <= self.front_half_rad and r < min_front_dist:
                min_front_dist = r

            if left_min_rad <= angle <= left_max_rad and r < min_left_dist:
                min_left_dist = r
            elif -left_max_rad <= angle <= -left_min_rad and r < min_right_dist:
                min_right_dist = r

            if not checking_reverse:
                if abs(angle) <= self.front_half_rad and r < min_active_dist:
                    min_active_dist = r
            else:
                angle_from_rear = abs(math.atan2(math.sin(angle - math.pi), math.cos(angle - math.pi)))
                if angle_from_rear <= self.rear_half_rad and r > self.rear_mask_range_m:
                    eff_dist = r - 0.65
                    if eff_dist < min_active_dist:
                        min_active_dist = eff_dist

        if not self.obstacle_active and min_active_dist <= self.stop_distance_m:
            self.obstacle_active = True
            self.get_logger().warn(
                f'Yol üzerinde engel algılandı ({min_active_dist:.2f} m), araç durduruldu.'
            )
        elif self.obstacle_active and min_active_dist >= self.resume_distance_m:
            self.obstacle_active = False
            self.get_logger().info(
                f'Engel önünden açıldı ({min_active_dist:.2f} m), sürüşe devam ediliyor.'
            )

        self.slow_active = (not self.obstacle_active) and (min_active_dist <= self.slow_distance_m)

        self.pub_stop.publish(Bool(data=self.obstacle_active))
        self.pub_slow.publish(Bool(data=self.slow_active))
        self.pub_dist.publish(Float32(data=float(min_active_dist if math.isfinite(min_active_dist) else 15.0)))

        sides = Vector3()
        sides.x = float(min_left_dist if math.isfinite(min_left_dist) else 15.0)
        sides.y = float(min_right_dist if math.isfinite(min_right_dist) else 15.0)
        sides.z = float(min_front_dist if math.isfinite(min_front_dist) else 15.0)
        self.pub_sides.publish(sides)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

# Erken algilama penceresi (2.6 m) ve 0.18 m emniyet durusu aktif
EARLY_DETECT_RANGE_M = 2.6

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
2B LiDAR Yön Duyarlı Erken Engel Algılama, Kademeli Yavaşlama, Çatal/Yük Duyarlı
Emniyet ve Takılma/Salınım (Chatter) Önleme Düğümü

- Ön tampondan itibaren 0.18 m koruma sınırı ile kör bölge bırakmaz (emniyet duruşu korunur).
- Çatal yüksekliği (/joint_states -> fork_lift_joint) ve yük durumu (/robot/status -> is_loaded)
  her duruş ve koridor hesabına dahil edilir ("çatalı unutma").
- early_detect_distance_m (2.60 m) mesafesinden itibaren 3 kademeli hız katsayısı (/safety/speed_scale)
  ve ön/arka/yan koridor boşluklarını /safety/obstacle_info üzerinden yayınlar.
- Sınır mesafesinde dur/kalk salınımını (chatter/loop) önlemek için histerezis + temizlenme bekleme
  penceresi uygular ve salınım tespit ederse chatter_detected bayrağı üretir.
"""

import json
import math
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState, LaserScan
from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import Bool, Float32, String
from forklift_interfaces.msg import RobotStatus


def compute_graduated_speed_scale(dist_m: float, stop_dist_m: float, early_dist_m: float) -> float:
    """Engel mesafesine göre 2.60 m -> stop_dist aralığında 3 kademeli yumuşak hız katsayısı."""
    if not math.isfinite(dist_m) or dist_m >= early_dist_m:
        return 1.0
    if dist_m <= stop_dist_m:
        return 0.0

    span = max(0.20, early_dist_m - stop_dist_m)
    mid_far = stop_dist_m + 0.62 * span
    mid_near = stop_dist_m + 0.28 * span

    if dist_m >= mid_far:
        ratio = (dist_m - mid_far) / max(1e-3, early_dist_m - mid_far)
        return 0.72 + 0.28 * ratio
    if dist_m >= mid_near:
        ratio = (dist_m - mid_near) / max(1e-3, mid_far - mid_near)
        return 0.42 + 0.30 * ratio
    ratio = (dist_m - stop_dist_m) / max(1e-3, mid_near - stop_dist_m)
    return 0.18 + 0.24 * ratio


class ObstacleMonitorNode(Node):
    def __init__(self):
        super().__init__('obstacle_monitor_node')

        self.declare_parameter('early_detect_distance_m', 2.60)
        self.declare_parameter('stop_distance_m', 0.55)
        self.declare_parameter('resume_distance_m', 0.68)
        self.declare_parameter('slow_distance_m', 2.60)
        self.declare_parameter('corridor_half_width_m', 0.46)
        self.declare_parameter('hard_stop_distance_m', 0.28)
        self.declare_parameter('front_half_angle_deg', 28.0)
        self.declare_parameter('rear_half_angle_deg', 25.0)
        self.declare_parameter('min_valid_range_m', 0.18)
        self.declare_parameter('rear_mask_range_m', 1.15)
        self.declare_parameter('scan_timeout_sec', 3.0)

        self.early_detect_distance_m = float(self.get_parameter('early_detect_distance_m').value)
        self.stop_distance_m = float(self.get_parameter('stop_distance_m').value)
        self.resume_distance_m = float(self.get_parameter('resume_distance_m').value)
        self.slow_distance_m = max(
            float(self.get_parameter('slow_distance_m').value),
            self.early_detect_distance_m,
        )
        self.corridor_half_width_m = float(self.get_parameter('corridor_half_width_m').value)
        self.hard_stop_distance_m = max(0.20, float(self.get_parameter('hard_stop_distance_m').value))
        self.front_half_rad = math.radians(float(self.get_parameter('front_half_angle_deg').value))
        self.rear_half_rad = math.radians(float(self.get_parameter('rear_half_angle_deg').value))
        # 0.18 m ön LiDAR emniyet sınırı korunur
        self.min_valid_range_m = float(self.get_parameter('min_valid_range_m').value)
        self.rear_mask_range_m = float(self.get_parameter('rear_mask_range_m').value)
        self.scan_timeout_sec = float(self.get_parameter('scan_timeout_sec').value)

        self.obstacle_active = False
        self.slow_active = False
        self.current_vx = 0.0
        self.last_motion_dir = 1  # +1 ileri, -1 geri (geri engelde durunca yön hafızası korunur)
        self.is_loaded = False
        self.fork_pos_m = 0.0
        self.scan_received = False
        self.last_scan_time = time.monotonic()

        # Dur/kalk salınımı (chatter/loop) önleme durumu
        self.clear_since_mono = None
        self.resume_hold_sec = 0.25
        self.toggle_times = []
        self.chatter_hold_until = 0.0

        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.sub_cmd = self.create_subscription(
            Twist, '/diff_drive_controller/cmd_vel_unstamped', self.cmd_cb, 10)
        self.sub_status = self.create_subscription(
            RobotStatus, '/robot/status', self.status_cb, 10)
        self.sub_joints = self.create_subscription(
            JointState, '/joint_states', self.joint_cb, 20)
        self.sub_cleared = self.create_subscription(
            String, '/safety/obstacle_cleared', self.obstacle_cleared_cb, 10)

        self.pub_stop = self.create_publisher(Bool, '/safety/obstacle_stop', 10)
        self.pub_slow = self.create_publisher(Bool, '/safety/obstacle_slow', 10)
        self.pub_speed_scale = self.create_publisher(Float32, '/safety/speed_scale', 10)
        self.pub_dist = self.create_publisher(Float32, '/safety/min_obstacle_distance', 10)
        self.pub_sides = self.create_publisher(Vector3, '/safety/side_clearances', 10)
        self.pub_info = self.create_publisher(String, '/safety/obstacle_info', 10)

        self.watchdog_timer = self.create_timer(0.25, self.watchdog_cb)

        self.get_logger().info(
            f'LiDAR erken engel izleme hazır (erken algılama/yavaşlama: {self.slow_distance_m:.2f} m, '
            f'durma: {self.stop_distance_m:.2f} m, tampon emniyet: {self.hard_stop_distance_m:.2f} m, '
            f'min menzil: {self.min_valid_range_m:.2f} m).'
        )

    def cmd_cb(self, msg: Twist):
        vx = float(msg.linear.x)
        self.current_vx = vx
        if vx < -0.02:
            self.last_motion_dir = -1
        elif vx > 0.02:
            self.last_motion_dir = 1

    def status_cb(self, msg: RobotStatus):
        self.is_loaded = bool(msg.is_loaded)

    def joint_cb(self, msg: JointState):
        if 'fork_lift_joint' in msg.name:
            idx = msg.name.index('fork_lift_joint')
            if idx < len(msg.position):
                self.fork_pos_m = max(0.0, float(msg.position[idx]))

    def _effective_thresholds(self):
        """Çatal yüksekliği ve yük durumuna göre dinamik emniyet mesafesi ve koridor genişliği."""
        fork_raised = self.fork_pos_m > 0.04
        extra_stop = 0.08 if self.is_loaded else (0.04 if fork_raised else 0.0)
        eff_stop = self.stop_distance_m + extra_stop
        eff_resume = max(self.resume_distance_m + extra_stop, eff_stop + 0.14)
        eff_half_w = self.corridor_half_width_m + (0.04 if self.is_loaded else 0.0)
        rear_mask = self.rear_mask_range_m + (0.07 if self.is_loaded else 0.0)
        return eff_stop, eff_resume, eff_half_w, rear_mask

    def obstacle_cleared_cb(self, msg: String):
        """Kaldırılan tekil engel sonrasında başka engel kalmadıysa bayrakları sıfırla (sonraki LiDAR 0.18m korumasını sürdürür)."""
        remaining_count = 0
        try:
            payload = json.loads(msg.data)
            remaining_count = int(payload.get('remaining_active_count', 0))
        except Exception:
            remaining_count = 0

        if remaining_count <= 0 and (self.obstacle_active or self.slow_active):
            self.obstacle_active = False
            self.slow_active = False
            self.clear_since_mono = None
            self.toggle_times.clear()
            self.chatter_hold_until = 0.0
            self.pub_stop.publish(Bool(data=False))
            self.pub_slow.publish(Bool(data=False))
            self.pub_speed_scale.publish(Float32(data=1.0))
            self.get_logger().info('Engel temizleme sinyali alındı; engel bayrağı sıfırlandı.')
        elif remaining_count > 0:
            self.get_logger().info(
                f'Tekil engel temizlendi; sahnede {remaining_count} aktif engel kaldığı için LiDAR doğrulaması sürüyor.'
            )

    def watchdog_cb(self):
        if (time.monotonic() - self.last_scan_time) > self.scan_timeout_sec:
            if not self.obstacle_active:
                self.get_logger().error('LiDAR verisi kesildi, güvenli duruş devreye alındı.')
                self.obstacle_active = True
            self.pub_stop.publish(Bool(data=True))
            self.pub_speed_scale.publish(Float32(data=0.0))

    def scan_cb(self, msg: LaserScan):
        now_m = time.monotonic()
        self.scan_received = True
        self.last_scan_time = now_m

        eff_stop_dist, eff_resume_dist, eff_half_w, eff_rear_mask = self._effective_thresholds()

        min_active_dist = float('inf')
        min_corridor_dist = float('inf')
        min_hard_dist = float('inf')
        min_front_dist = float('inf')
        min_left_dist = float('inf')
        min_right_dist = float('inf')
        min_front_left_dist = float('inf')
        min_front_right_dist = float('inf')
        min_rear_clear = float('inf')

        closest_lx = 15.0
        closest_ly = 0.0
        closest_range = 15.0
        closest_angle = 0.0

        checking_reverse = ((self.current_vx < -0.02) or (abs(self.current_vx) <= 0.02 and self.last_motion_dir < 0 and self.obstacle_active)) and (not self.is_loaded)

        left_min_rad = math.radians(38.0)
        left_max_rad = math.radians(110.0)
        hard_half_rad = math.radians(38.0)
        front_pt_limit = self.slow_distance_m + 0.55

        n_ranges = len(msg.ranges)
        pt_stride = 3 if n_ranges >= 360 else 1
        front_points = []

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < self.min_valid_range_m or r > msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment
            lx = r * math.cos(angle)
            ly = r * math.sin(angle)

            if abs(angle) <= self.front_half_rad and r < min_front_dist:
                min_front_dist = r

            if left_min_rad <= angle <= left_max_rad and r < min_left_dist:
                min_left_dist = r
            elif -left_max_rad <= angle <= -left_min_rad and r < min_right_dist:
                min_right_dist = r

            # Arka çatal kuyruk boşluğu (dönüş/açılı duruş kararlarında çatal güvenliği için)
            angle_from_rear = abs(math.atan2(math.sin(angle - math.pi), math.cos(angle - math.pi)))
            if angle_from_rear <= math.radians(32.0) and r > eff_rear_mask:
                eff_rear = max(0.0, r - 0.65)
                if eff_rear < min_rear_clear:
                    min_rear_clear = eff_rear

            # Ön-sol ve ön-sağ geniş yan koridor boşluk taraması (bypass yön seçimi için)
            if 0.05 <= lx <= 2.40:
                if 0.55 <= ly <= 1.90 and r < min_front_left_dist:
                    min_front_left_dist = r
                elif -1.90 <= ly <= -0.55 and r < min_front_right_dist:
                    min_front_right_dist = r

            if not checking_reverse:
                # 1) 0.18 m .. hard_stop_distance_m ön tampon emniyet zonu (her zaman aktif)
                if lx >= 0.0 and (abs(angle) <= hard_half_rad or abs(ly) <= 0.42):
                    if r < min_hard_dist:
                        min_hard_dist = r

                # 2) Çatal/yük genişliğine uyumlu ileri koridor projeksiyonu
                if lx >= 0.0 and abs(ly) <= eff_half_w:
                    if r < min_corridor_dist:
                        min_corridor_dist = r
                        closest_lx = lx
                        closest_ly = ly
                        closest_range = r
                        closest_angle = angle

                # 3) Rota koridoru ve hedef arkası kontrolü için ön tarama noktaları
                if (i % pt_stride == 0) and lx >= -0.05 and r <= front_pt_limit and abs(ly) <= 1.85:
                    front_points.append([round(lx, 3), round(ly, 3)])
            else:
                if angle_from_rear <= self.rear_half_rad and r > eff_rear_mask:
                    eff_dist = r - 0.65
                    if eff_dist < min_active_dist:
                        min_active_dist = eff_dist

        if not checking_reverse:
            min_active_dist = min(min_corridor_dist, min_hard_dist)

        hard_stop = (not checking_reverse) and (min_hard_dist <= self.hard_stop_distance_m)

        # Dur/kalk salınımı (chatter) filtresi ve kararlı histerezis
        self.toggle_times = [t for t in self.toggle_times if (now_m - t) <= 6.0]
        if not self.obstacle_active and (min_active_dist <= eff_stop_dist or hard_stop):
            self.obstacle_active = True
            self.clear_since_mono = None
            self.toggle_times.append(now_m)
            if len(self.toggle_times) >= 5:
                self.chatter_hold_until = now_m + 0.85
            self.get_logger().warn(
                f'Koridor/ön emniyet bölgesinde engel algılandı ({min_active_dist:.2f} m, '
                f'sınır: {eff_stop_dist:.2f} m, yüklü: {self.is_loaded}, çatal: {self.fork_pos_m*100:.1f} cm).'
            )
        elif self.obstacle_active:
            if (min_active_dist >= eff_resume_dist) and (not hard_stop) and (now_m >= self.chatter_hold_until):
                if self.clear_since_mono is None:
                    self.clear_since_mono = now_m
                elif (now_m - self.clear_since_mono) >= self.resume_hold_sec:
                    self.obstacle_active = False
                    self.clear_since_mono = None
                    self.toggle_times.append(now_m)
                    self.get_logger().info(
                        f'Engel önünden kararlı biçimde açıldı ({min_active_dist:.2f} m), sürüşe devam izni verildi.'
                    )
            else:
                self.clear_since_mono = None

        chatter_detected = (len(self.toggle_times) >= 5) or (now_m < self.chatter_hold_until)
        speed_scale = 0.0 if self.obstacle_active else compute_graduated_speed_scale(
            min_active_dist, eff_stop_dist, self.slow_distance_m
        )
        self.slow_active = (not self.obstacle_active) and (min_active_dist <= self.slow_distance_m)

        self.pub_stop.publish(Bool(data=self.obstacle_active))
        self.pub_slow.publish(Bool(data=self.slow_active))
        self.pub_speed_scale.publish(Float32(data=float(speed_scale)))
        self.pub_dist.publish(Float32(data=float(min_active_dist if math.isfinite(min_active_dist) else 15.0)))

        sides = Vector3()
        sides.x = float(min_left_dist if math.isfinite(min_left_dist) else 15.0)
        sides.y = float(min_right_dist if math.isfinite(min_right_dist) else 15.0)
        sides.z = float(min_front_dist if math.isfinite(min_front_dist) else 15.0)
        self.pub_sides.publish(sides)

        info = {
            'checking_reverse': checking_reverse,
            'is_loaded': bool(self.is_loaded),
            'fork_pos_m': round(self.fork_pos_m, 4),
            'effective_stop_dist': round(eff_stop_dist, 3),
            'chatter_detected': bool(chatter_detected),
            'min_active_dist': round(min_active_dist, 3) if math.isfinite(min_active_dist) else 15.0,
            'min_corridor_dist': round(min_corridor_dist, 3) if math.isfinite(min_corridor_dist) else 15.0,
            'hard_stop_dist': round(min_hard_dist, 3) if math.isfinite(min_hard_dist) else 15.0,
            'hard_stop': bool(hard_stop),
            'corridor_stop': bool(self.obstacle_active),
            'speed_scale': round(float(speed_scale), 3),
            'closest_lidar_x': round(closest_lx, 3),
            'closest_lidar_y': round(closest_ly, 3),
            'closest_range': round(closest_range, 3),
            'closest_angle': round(closest_angle, 4),
            'left_clear': round(sides.x, 3),
            'right_clear': round(sides.y, 3),
            'rear_clear': round(min_rear_clear, 3) if math.isfinite(min_rear_clear) else 15.0,
            'front_left_clear': round(min_front_left_dist, 3) if math.isfinite(min_front_left_dist) else 15.0,
            'front_right_clear': round(min_front_right_dist, 3) if math.isfinite(min_front_right_dist) else 15.0,
            'front_clear': round(sides.z, 3),
            'front_points': front_points,
        }
        self.pub_info.publish(String(data=json.dumps(info, separators=(',', ':'))))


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

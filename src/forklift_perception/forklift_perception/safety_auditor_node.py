#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Ceza Puanı ve Yük Güvenliği Denetleyici Düğümü

İzlenen ihlaller:
- load_drop (+20): Yüklü sürüş sırasında çatalın düşmesi / yük kaybı
- wrong_dropoff (+15): RFID veya işaretli alan dışına hatalı bırakma
- collision (+25): Çok yakın çarpma teması (LiDAR < 0.14 m)
- silent_obstacle_wait (+10): Engel önünde ikaz sesi vermeden bekleme
- early_bypass (+15): 15 saniye dolmadan engelin etrafından dolaşma
"""

import json
import math
import threading
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from forklift_interfaces.msg import RobotStatus


class SafetyAuditorNode(Node):
    PENALTY_WEIGHTS = {
        'load_drop': 20,
        'wrong_dropoff': 15,
        'collision': 25,
        'silent_obstacle_wait': 10,
        'early_bypass': 15,
    }

    def __init__(self):
        super().__init__('safety_auditor_node')

        self.lock = threading.Lock()
        self.counts = {k: 0 for k in self.PENALTY_WEIGHTS}
        self.total_points = 0
        self.events = []
        self.last_violation_time = {}

        self.is_loaded = False
        self.state_id = RobotStatus.STATE_IDLE
        self.obstacle_detected = False
        self.obstacle_since = None
        self.warning_seen_for_obstacle = False
        self.fork_pos = 0.0

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_penalties = self.create_publisher(String, '/safety/penalties', latched_qos)

        self.create_subscription(RobotStatus, '/robot/status', self.status_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 20)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(String, '/safety/warning_sound', self.warning_cb, 10)
        self.create_subscription(String, '/safety/bypass_event', self.bypass_cb, 10)
        self.create_subscription(String, '/safety/dropoff_check', self.dropoff_cb, 10)

        self.create_timer(1.0, self.audit_tick)
        self.publish_summary()
        self.get_logger().info('Ceza puanı ve yük güvenliği denetleyicisi hazır (/safety/penalties).')

    def _record_violation(self, key: str, detail: str, cooldown: float = 8.0):
        now = time.monotonic()
        with self.lock:
            if (now - self.last_violation_time.get(key, -1e9)) < cooldown:
                return
            self.last_violation_time[key] = now
            pts = self.PENALTY_WEIGHTS.get(key, 10)
            self.counts[key] = self.counts.get(key, 0) + 1
            self.total_points += pts
            entry = {
                'type': key,
                'points': pts,
                'detail': detail,
                'timestamp': time.strftime('%H:%M:%S'),
            }
            self.events.append(entry)
            if len(self.events) > 50:
                self.events = self.events[-50:]
        self.get_logger().error(f'İhlal kaydedildi ({key}, +{pts} puan): {detail}')
        self.publish_summary()

    def status_cb(self, msg: RobotStatus):
        self.is_loaded = bool(msg.is_loaded)
        self.state_id = int(msg.state_id)
        if msg.obstacle_detected and not self.obstacle_detected:
            self.obstacle_since = time.monotonic()
            self.warning_seen_for_obstacle = False
        elif not msg.obstacle_detected:
            self.obstacle_since = None
            self.warning_seen_for_obstacle = False
        self.obstacle_detected = bool(msg.obstacle_detected)

    def joint_cb(self, msg: JointState):
        if 'fork_lift_joint' in msg.name:
            idx = msg.name.index('fork_lift_joint')
            if idx < len(msg.position):
                self.fork_pos = float(msg.position[idx])

    def scan_cb(self, msg: LaserScan):
        for r in msg.ranges[::4]:
            if math.isfinite(r) and 0.05 < r < 0.14:
                self._record_violation('collision', f'LiDAR çok yakın temas tespit etti ({r:.2f} m).')
                break

    def warning_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if data.get('active'):
                self.warning_seen_for_obstacle = True
        except Exception:
            pass

    def bypass_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            wait_sec = float(data.get('wait_sec', 0.0))
            if wait_sec < 14.8:
                self._record_violation(
                    'early_bypass',
                    f'15 sn dolmadan engelin etrafından dolaşma başlatıldı ({wait_sec:.1f} sn).'
                )
        except Exception:
            pass

    def dropoff_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not data.get('verified', True):
                self._record_violation(
                    'wrong_dropoff',
                    f'Hedef/RFID veya konum uyuşmazlığı: istasyon={data.get("station")}, '
                    f'beklenen={data.get("expected_station")}, hata={float(data.get("pos_error_m", 0))*100:.1f} cm.'
                )
        except Exception:
            pass

    def audit_tick(self):
        # Yüklü sürüşte (TASK_PROCESSING dışında) çatal 8 cm altına düşerse yük düşmesi say
        if self.is_loaded and self.state_id not in (RobotStatus.STATE_TASK_PROCESSING,) and self.fork_pos < 0.08:
            self._record_violation(
                'load_drop',
                f'Yüklü sürüşte çatal yüksekliği güvenli sınırın altına düştü ({self.fork_pos*100:.1f} cm).'
            )

        # Engel önünde 2.5 sn'den fazla ikaz sesi olmadan beklenirse ihlal yaz
        if self.obstacle_detected and self.obstacle_since is not None:
            if (time.monotonic() - self.obstacle_since) > 2.8 and not self.warning_seen_for_obstacle:
                self._record_violation(
                    'silent_obstacle_wait',
                    'Engel önünde ikaz sesi üretilmeden bekleniyor.'
                )

        self.publish_summary()

    def publish_summary(self):
        with self.lock:
            payload = {
                'total_penalty_points': self.total_points,
                'counts': dict(self.counts),
                'events': list(self.events[-20:]),
            }
        self.pub_penalties.publish(String(data=json.dumps(payload, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = SafetyAuditorNode()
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

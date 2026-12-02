#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
RFID Etiket Okuma, Harita Konum Eşleme ve Kalıcı İşaretçi (MarkerArray) Düğümü

Özellikler:
- /rfid/raw_read (std_msgs/String) üzerinden düz metin ("RFID_101") veya JSON
  ({"tag_id":"RFID_101","source":"serial"}) formatında okuma kabul eder.
- İsteğe bağlı seri port (USB RFID okuyucu) desteği (serial_port parametresi doluysa).
- İsteğe bağlı simülasyon RFID transponderları (enable_sim_rfid_tags:=true) ile
  forklift parkurdaki önemli noktalardan geçerken otomatik RFID okuması üretir.
- Her okunan RFID etiketini robotun o andaki harita koordinatı (x, y), aktif görev,
  aktif düğüm ve zaman damgasıyla eşleştirir.
- /rfid/detection (RfidDetection), /rfid/markers (MarkerArray) ve /rfid/history_json
  (String) topic'lerine kalıcı olarak yayınlar.
"""

import json
import math
import threading
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from forklift_interfaces.msg import RfidDetection, RobotStatus


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class RfidMapperNode(Node):
    # Simülasyon parkurundaki sanal RFID transponder konumları (World/Map koordinatları)
    SIM_TRANSPONDERS = {
        'RFID-START-00': (-5.20, -3.00),
        'RFID-A1-101':   (-5.20,  2.50),
        'RFID-A2-102':   (-3.60,  2.50),
        'RFID-A3-103':   (-2.00,  2.50),
        'RFID-GATE-Q5':  (-1.30, -1.00),
        'RFID-GATE-Q6':  ( 1.30, -1.00),
        'RFID-B1-201':   ( 5.20,  2.20),
        'RFID-B2-202':   ( 5.20, -1.00),
        'RFID-B3-203':   ( 5.20, -3.20),
    }

    def __init__(self):
        super().__init__('rfid_mapper_node')

        self.declare_parameter('enable_sim_rfid_tags', True)
        self.declare_parameter('sim_read_radius_m', 0.38)
        self.declare_parameter('sim_cooldown_sec', 18.0)
        self.declare_parameter('serial_port', '')
        self.declare_parameter('serial_baud', 9600)
        self.declare_parameter('spawn_x', -5.2)
        self.declare_parameter('spawn_y', -3.0)
        self.declare_parameter('spawn_yaw', 1.57079632679)

        self.enable_sim_tags = bool(self.get_parameter('enable_sim_rfid_tags').value)
        self.sim_radius = float(self.get_parameter('sim_read_radius_m').value)
        self.sim_cooldown = float(self.get_parameter('sim_cooldown_sec').value)
        self.serial_port = str(self.get_parameter('serial_port').value).strip()
        self.serial_baud = int(self.get_parameter('serial_baud').value)
        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)

        self.robot_x = self.spawn_x
        self.robot_y = self.spawn_y
        self.robot_yaw = self.spawn_yaw
        self.loc_odom_received = False
        self.pose_ready = False

        self.active_node = 'START'
        self.active_task = '-'
        self.start_wall = time.monotonic()

        # Kalıcı RFID harita kayıtları: tag_id -> dict
        self.lock = threading.Lock()
        self.tag_records = {}
        self.read_log = []
        self.sim_last_read = {}

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.pub_detection = self.create_publisher(RfidDetection, '/rfid/detection', 20)
        self.pub_markers = self.create_publisher(MarkerArray, '/rfid/markers', latched_qos)
        self.pub_history = self.create_publisher(String, '/rfid/history_json', latched_qos)

        self.sub_raw = self.create_subscription(String, '/rfid/raw_read', self.raw_read_cb, 20)
        self.sub_loc = self.create_subscription(Odometry, '/localization/odom', self.loc_odom_cb, 20)
        self.sub_odom = self.create_subscription(Odometry, '/diff_drive_controller/odom', self.odom_cb, 20)
        self.sub_status = self.create_subscription(RobotStatus, '/robot/status', self.status_cb, 10)

        self.timer_sim = self.create_timer(0.2, self.sim_rfid_check_cb)
        self.timer_pub = self.create_timer(1.0, self.publish_persistent_state)

        if self.serial_port:
            self.serial_thread = threading.Thread(target=self._serial_reader_loop, daemon=True)
            self.serial_thread.start()

        self.get_logger().info(
            f'RFID Harita İşleyici Düğümü Aktif '
            f'(Simülasyon Etiketleri: {"AÇIK" if self.enable_sim_tags else "KAPALI"} | '
            f'Giriş Topic: /rfid/raw_read | Marker: /rfid/markers).'
        )

    def loc_odom_cb(self, msg: Odometry):
        self.loc_odom_received = True
        self.pose_ready = True
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.robot_yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)

    def odom_cb(self, msg: Odometry):
        if self.loc_odom_received:
            return
        self.pose_ready = True
        ox = float(msg.pose.pose.position.x)
        oy = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        oyaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        c = math.cos(self.spawn_yaw)
        s = math.sin(self.spawn_yaw)
        self.robot_x = self.spawn_x + ox * c - oy * s
        self.robot_y = self.spawn_y + ox * s + oy * c
        self.robot_yaw = math.atan2(math.sin(self.spawn_yaw + oyaw), math.cos(self.spawn_yaw + oyaw))

    def status_cb(self, msg: RobotStatus):
        self.active_node = msg.current_node if msg.current_node else 'START'
        p = msg.current_pickup_target or '-'
        d = msg.current_dropoff_target or '-'
        self.active_task = f'{p} -> {d}' if (p != '-' and d != '-') else 'BEKLEME'

    def raw_read_cb(self, msg: String):
        raw = msg.data.strip()
        if not raw:
            return
        tag_id = raw
        source = 'topic'
        if raw.startswith('{'):
            try:
                parsed = json.loads(raw)
                tag_id = str(parsed.get('tag_id', '')).strip()
                source = str(parsed.get('source', 'topic')).strip() or 'topic'
            except Exception:
                pass
        if tag_id:
            self.record_rfid_read(tag_id, source)

    def sim_rfid_check_cb(self):
        if not self.enable_sim_tags or not self.pose_ready:
            return
        now = time.monotonic()
        for tag_id, (tx, ty) in self.SIM_TRANSPONDERS.items():
            if math.hypot(self.robot_x - tx, self.robot_y - ty) <= self.sim_radius:
                last_t = self.sim_last_read.get(tag_id, -1e9)
                if (now - last_t) >= self.sim_cooldown:
                    self.sim_last_read[tag_id] = now
                    self.record_rfid_read(tag_id, 'sim_rfid')

    def _serial_reader_loop(self):
        try:
            import serial  # type: ignore
        except ImportError:
            self.get_logger().warn('pyserial kurulu değil; seri port RFID okuyucu devre dışı.')
            return
        try:
            with serial.Serial(self.serial_port, self.serial_baud, timeout=1.0) as ser:
                self.get_logger().info(f'Seri RFID okuyucu bağlandı: {self.serial_port} @ {self.serial_baud}')
                while rclpy.ok():
                    line = ser.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        self.record_rfid_read(line, 'serial')
        except Exception as exc:
            self.get_logger().warn(f'Seri RFID okuyucu hatası ({self.serial_port}): {exc}')

    def record_rfid_read(self, tag_id: str, source: str):
        now_ros = self.get_clock().now().to_msg()
        elapsed = float(time.monotonic() - self.start_wall)
        wall_str = time.strftime('%H:%M:%S')
        rx = float(self.robot_x)
        ry = float(self.robot_y)
        ryaw = float(self.robot_yaw)
        node_name = self.active_node
        task_name = self.active_task

        det = RfidDetection()
        det.header.stamp = now_ros
        det.header.frame_id = 'map'
        det.tag_id = tag_id
        det.reader_source = source
        det.active_node = node_name
        det.active_task = task_name
        det.map_x = rx
        det.map_y = ry
        det.map_yaw = ryaw
        det.read_time_sec = elapsed
        self.pub_detection.publish(det)

        with self.lock:
            prev = self.tag_records.get(tag_id)
            count = (prev['read_count'] + 1) if prev else 1
            entry = {
                'tag_id': tag_id,
                'reader_source': source,
                'active_node': node_name,
                'active_task': task_name,
                'map_x': round(rx, 3),
                'map_y': round(ry, 3),
                'map_yaw_deg': round(math.degrees(ryaw), 1),
                'read_time_sec': round(elapsed, 2),
                'read_time_str': wall_str,
                'read_count': count,
                'first_seen_str': prev['first_seen_str'] if prev else wall_str,
            }
            self.tag_records[tag_id] = entry
            self.read_log.append(dict(entry))
            if len(self.read_log) > 80:
                self.read_log = self.read_log[-80:]

        self.get_logger().info(
            f'[RFID OKUNDU] ID: {tag_id} | Kaynak: {source} | Harita: ({rx:.2f}, {ry:.2f}) m | '
            f'Düğüm: {node_name} | Görev: {task_name}'
        )
        self.publish_persistent_state()

    def publish_persistent_state(self):
        now_ros = self.get_clock().now().to_msg()
        with self.lock:
            tags = list(self.tag_records.values())
            logs = list(self.read_log)

        # 1) Kalıcı RViz2 MarkerArray (/rfid/markers)
        ma = MarkerArray()
        for idx, t in enumerate(tags):
            # Silindir işaretçi pini
            pin = Marker()
            pin.header.frame_id = 'map'
            pin.header.stamp = now_ros
            pin.ns = 'rfid_pins'
            pin.id = idx * 2
            pin.type = Marker.CYLINDER
            pin.action = Marker.ADD
            pin.pose.position.x = float(t['map_x'])
            pin.pose.position.y = float(t['map_y'])
            pin.pose.position.z = 0.12
            pin.pose.orientation.w = 1.0
            pin.scale.x = 0.22
            pin.scale.y = 0.22
            pin.scale.z = 0.24
            if t['reader_source'] == 'sim_rfid':
                pin.color.r, pin.color.g, pin.color.b, pin.color.a = 0.95, 0.25, 0.85, 0.92
            else:
                pin.color.r, pin.color.g, pin.color.b, pin.color.a = 1.0, 0.78, 0.08, 0.96
            ma.markers.append(pin)

            # Metin etiketi
            lbl = Marker()
            lbl.header.frame_id = 'map'
            lbl.header.stamp = now_ros
            lbl.ns = 'rfid_labels'
            lbl.id = idx * 2 + 1
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = float(t['map_x'])
            lbl.pose.position.y = float(t['map_y'])
            lbl.pose.position.z = 0.45
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.22
            lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = 1.0, 1.0, 1.0, 1.0
            lbl.text = f"{t['tag_id']}\n({t['map_x']:.2f}, {t['map_y']:.2f})"
            ma.markers.append(lbl)

        self.pub_markers.publish(ma)

        # 2) Kontrol Paneli için JSON geçmişi (/rfid/history_json)
        payload = json.dumps({'tags': tags, 'log': logs[-30:]}, ensure_ascii=False)
        msg = String()
        msg.data = payload
        self.pub_history.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RfidMapperNode()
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

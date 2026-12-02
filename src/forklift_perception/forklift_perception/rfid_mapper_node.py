#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
İstasyon RFID Etiket Okuyucu ve Harita İşleyici Düğümü

- Yalnızca yükleme/boşaltma istasyonlarındaki RFID etiketlerini dış konfigürasyondan
  (rfid_tags.yaml) yükler; /rfid/update_metadata üzerinden çalışma anında güncellenebilir.
- /rfid/raw_read topic'i, isteğe bağlı seri port veya simülasyon transponderı ile
  okunan her etiketi robotun o andaki harita (x, y) koordinatıyla eşler.
- /rfid/detection, /rfid/markers (kalıcı RViz işaretçisi) ve /rfid/history_json yayınlar.
"""

import json
import math
import os
import threading
import time
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray
from forklift_interfaces.msg import RfidDetection, RobotStatus


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class RfidMapperNode(Node):
    def __init__(self):
        super().__init__('rfid_mapper_node')

        self.declare_parameter('enable_sim_rfid_tags', True)
        self.declare_parameter('sim_read_radius_m', 0.65)
        self.declare_parameter('sim_cooldown_sec', 6.0)
        self.declare_parameter('rfid_config_file', '')
        self.declare_parameter('serial_port', '')
        self.declare_parameter('serial_baud', 9600)
        self.declare_parameter('spawn_x', -5.2)
        self.declare_parameter('spawn_y', -2.15)
        self.declare_parameter('spawn_yaw', 1.57079632679)

        self.enable_sim_tags = bool(self.get_parameter('enable_sim_rfid_tags').value)
        self.sim_radius = float(self.get_parameter('sim_read_radius_m').value)
        self.sim_cooldown = float(self.get_parameter('sim_cooldown_sec').value)
        self.rfid_config_file = str(self.get_parameter('rfid_config_file').value).strip()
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

        self.lock = threading.Lock()
        self.tag_catalog = {}   # tag_id -> metadata dict (station, role, target_station, load_kg, cargo_desc, x, y)
        self.tag_records = {}   # tag_id -> okunmuş kalıcı harita kaydı
        self.read_log = []
        self.sim_last_read = {}

        self._load_tag_catalog()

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
        self.sub_meta = self.create_subscription(String, '/rfid/update_metadata', self.update_meta_cb, 10)
        self.sub_loc = self.create_subscription(Odometry, '/localization/odom', self.loc_odom_cb, 20)
        self.sub_odom = self.create_subscription(Odometry, '/diff_drive_controller/odom', self.odom_cb, 20)
        self.sub_status = self.create_subscription(RobotStatus, '/robot/status', self.status_cb, 10)
        self.sub_restart = self.create_subscription(Bool, '/gui/start_mission', self.reset_mission_rfid_cb, 10)

        self.timer_sim = self.create_timer(0.2, self.sim_rfid_check_cb)
        self.timer_pub = self.create_timer(1.0, self.publish_persistent_state)

        if self.serial_port:
            self.serial_thread = threading.Thread(target=self._serial_reader_loop, daemon=True)
            self.serial_thread.start()

        self.get_logger().info(
            f'İstasyon RFID düğümü hazır ({len(self.tag_catalog)} istasyon etiketi yüklendi, '
            f'simülasyon: {"açık" if self.enable_sim_tags else "kapalı"}).'
        )

    def _load_tag_catalog(self):
        cfg_path = self.rfid_config_file
        if not cfg_path:
            runtime_rfid = os.path.expanduser('~/.forklift_runtime/active_rfid_tags.yaml')
            if os.path.isfile(runtime_rfid):
                cfg_path = runtime_rfid
        if not cfg_path:
            try:
                cfg_path = os.path.join(
                    get_package_share_directory('forklift_bringup'),
                    'config', 'rfid_tags.yaml'
                )
            except Exception:
                cfg_path = ''
        if cfg_path and os.path.isfile(cfg_path):
            try:
                with open(cfg_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                for item in data.get('tags', []):
                    tid = str(item.get('tag_id', '')).strip()
                    if tid:
                        self.tag_catalog[tid] = dict(item)
                self.get_logger().info(f'RFID kataloğu yüklendi: {cfg_path} ({len(self.tag_catalog)} etiket).')
                return
            except Exception as exc:
                self.get_logger().warn(f'RFID konfigürasyonu okunamadı ({cfg_path}): {exc}')

        # Yedek varsayılan A-F istasyon etiketleri (şartname uyumlu, START_PICK yok)
        defaults = [
            {'tag_id': 'RFID-START-DISPATCH', 'station': 'START', 'role': 'dispatch', 'target_station': 'A', 'next_pickup': 'A', 'load_kg': 0.0, 'cargo_desc': 'Başlangıç RF Yönlendirme -> İlk Yük Alımı: A', 'x': -5.20, 'y': -2.15},
            {'tag_id': 'RFID-ST-A', 'station': 'A', 'role': 'pickup', 'pallet': 'pallet_A', 'target_station': 'D', 'next_pickup': 'B', 'load_kg': 75.0, 'cargo_desc': '75 kg (pallet_A) | RF Hedef: D', 'x': -5.20, 'y': 2.50},
            {'tag_id': 'RFID-ST-B', 'station': 'B', 'role': 'pickup', 'pallet': 'pallet_B', 'target_station': 'E', 'next_pickup': 'C', 'load_kg': 75.0, 'cargo_desc': '75 kg (pallet_B) | RF Hedef: E', 'x': -3.60, 'y': 2.50},
            {'tag_id': 'RFID-ST-C', 'station': 'C', 'role': 'pickup', 'pallet': 'pallet_C', 'target_station': 'F', 'next_pickup': 'START', 'load_kg': 75.0, 'cargo_desc': '75 kg (pallet_C) | RF Hedef: F', 'x': -2.00, 'y': 2.50},
            {'tag_id': 'RFID-ST-D', 'station': 'D', 'role': 'dropoff', 'target_station': 'D', 'next_pickup': 'B', 'load_kg': 0.0, 'cargo_desc': 'İstasyon D boşaltma', 'x': 5.20, 'y': 2.20},
            {'tag_id': 'RFID-ST-E', 'station': 'E', 'role': 'dropoff', 'target_station': 'E', 'next_pickup': 'C', 'load_kg': 0.0, 'cargo_desc': 'İstasyon E boşaltma', 'x': 5.20, 'y': -1.00},
            {'tag_id': 'RFID-ST-F', 'station': 'F', 'role': 'dropoff', 'target_station': 'F', 'next_pickup': 'START', 'load_kg': 0.0, 'cargo_desc': 'İstasyon F boşaltma', 'x': 5.20, 'y': -3.20},
        ]
        for item in defaults:
            self.tag_catalog[item['tag_id']] = item

    def update_meta_cb(self, msg: String):
        """Çalışma anında RFID etiket özelliklerini güncelleme (JSON)."""
        try:
            payload = json.loads(msg.data)
            items = payload if isinstance(payload, list) else [payload]
            with self.lock:
                for item in items:
                    tid = str(item.get('tag_id', '')).strip()
                    if not tid:
                        continue
                    existing = self.tag_catalog.get(tid, {'tag_id': tid})
                    existing.update(item)
                    self.tag_catalog[tid] = existing
                    if tid in self.tag_records:
                        for k in ('station', 'role', 'target_station', 'load_kg', 'cargo_desc'):
                            if k in existing:
                                self.tag_records[tid][k] = existing[k]
            self.get_logger().info(f'RFID etiket özellikleri güncellendi ({len(items)} kayıt).')
            self.publish_persistent_state()
        except Exception as exc:
            self.get_logger().warn(f'RFID özellik güncellemesi geçersiz JSON: {exc}')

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
        self.active_task = f'{p} -> {d}' if (p != '-' and d != '-') else (p if p != '-' else 'BEKLEME')

    def reset_mission_rfid_cb(self, msg: Bool):
        """Panelden yeni görev başlatıldığında okunmuş RF geçmişini sıfırlar (gizli A-F yeniden başlar)."""
        if not msg.data:
            return
        with self.lock:
            self.tag_records.clear()
            self.read_log.clear()
            self.sim_last_read.clear()
        self.publish_persistent_state()
        self.get_logger().info('Yeni görev başlatıldı: RFID keşif geçmişi sıfırlandı.')

    def raw_read_cb(self, msg: String):
        raw = msg.data.strip()
        if not raw:
            return
        tag_id = raw
        source = 'topic'
        extra_meta = {}
        if raw.startswith('{'):
            try:
                parsed = json.loads(raw)
                tag_id = str(parsed.get('tag_id', '')).strip()
                source = str(parsed.get('source', 'topic')).strip() or 'topic'
                extra_meta = {k: v for k, v in parsed.items() if k not in ('tag_id', 'source')}
            except Exception:
                pass
        if tag_id:
            self.record_rfid_read(tag_id, source, extra_meta)

    def sim_rfid_check_cb(self):
        if not self.enable_sim_tags or not self.pose_ready:
            return
        now = time.monotonic()
        with self.lock:
            catalog_items = list(self.tag_catalog.items())
        for tag_id, meta in catalog_items:
            if 'x' not in meta or 'y' not in meta:
                continue
            tx = float(meta['x'])
            ty = float(meta['y'])
            if math.hypot(self.robot_x - tx, self.robot_y - ty) <= self.sim_radius:
                last_t = self.sim_last_read.get(tag_id, -1e9)
                if (now - last_t) >= self.sim_cooldown:
                    self.sim_last_read[tag_id] = now
                    self.record_rfid_read(tag_id, 'istasyon_rfid')

    def _serial_reader_loop(self):
        try:
            import serial  # type: ignore
        except ImportError:
            self.get_logger().warn('pyserial bulunamadı; seri RFID okuyucu kapalı.')
            return
        try:
            with serial.Serial(self.serial_port, self.serial_baud, timeout=1.0) as ser:
                self.get_logger().info(f'Seri RFID okuyucu bağlı: {self.serial_port} ({self.serial_baud})')
                while rclpy.ok():
                    line = ser.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        self.record_rfid_read(line, 'seri_okuyucu')
        except Exception as exc:
            self.get_logger().warn(f'Seri RFID okuyucu hatası: {exc}')

    def record_rfid_read(self, tag_id: str, source: str, extra_meta=None):
        now_ros = self.get_clock().now().to_msg()
        elapsed = float(time.monotonic() - self.start_wall)
        wall_str = time.strftime('%H:%M:%S')
        rx = float(self.robot_x)
        ry = float(self.robot_y)
        ryaw = float(self.robot_yaw)
        node_name = self.active_node
        task_name = self.active_task

        with self.lock:
            meta = dict(self.tag_catalog.get(tag_id, {}))
            if extra_meta:
                meta.update(extra_meta)
            station = str(meta.get('station', node_name))
            slot = str(meta.get('slot', ''))
            role = str(meta.get('role', 'test'))
            target_station = str(meta.get('target_station', ''))
            next_pickup = str(meta.get('next_pickup', ''))
            cargo_code = str(meta.get('cargo_code', ''))
            match_code = str(meta.get('match_code', ''))
            priority = int(meta.get('priority', 0) or 0)
            load_kg = float(meta.get('load_kg', 0.0))
            cargo_desc = str(meta.get('cargo_desc', 'Harici/test etiketi'))

            prev = self.tag_records.get(tag_id)
            count = (prev['read_count'] + 1) if prev else 1
            entry = {
                'tag_id': tag_id,
                'reader_source': source,
                'station': station,
                'slot': slot,
                'role': role,
                'target_station': target_station,
                'next_pickup': next_pickup,
                'cargo_code': cargo_code,
                'match_code': match_code,
                'priority': priority,
                'load_kg': load_kg,
                'cargo_desc': cargo_desc,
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

        det = RfidDetection()
        det.header.stamp = now_ros
        det.header.frame_id = 'map'
        det.tag_id = tag_id
        det.reader_source = source
        det.active_node = station
        slot_or_tgt = slot or target_station
        if slot_or_tgt:
            det.active_task = f'{role}:{slot_or_tgt}|{match_code}|{cargo_code}|P{priority}'
        else:
            det.active_task = task_name
        det.map_x = rx
        det.map_y = ry
        det.map_yaw = ryaw
        det.read_time_sec = elapsed
        self.pub_detection.publish(det)

        self.get_logger().info(
            f'RFID okundu: {tag_id} | İstasyon: {station} ({role}) | '
            f'Konum: ({rx:.2f}, {ry:.2f}) m | Özellik: {cargo_desc}'
        )
        self.publish_persistent_state()

    def publish_persistent_state(self):
        now_ros = self.get_clock().now().to_msg()
        with self.lock:
            tags = list(self.tag_records.values())
            logs = list(self.read_log)
            catalog = list(self.tag_catalog.values())

        ma = MarkerArray()
        for idx, t in enumerate(tags):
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
            pin.scale.x = 0.24
            pin.scale.y = 0.24
            pin.scale.z = 0.24
            if t['reader_source'] == 'istasyon_rfid':
                pin.color.r, pin.color.g, pin.color.b, pin.color.a = 0.92, 0.28, 0.88, 0.94
            else:
                pin.color.r, pin.color.g, pin.color.b, pin.color.a = 1.0, 0.78, 0.08, 0.96
            ma.markers.append(pin)

            lbl = Marker()
            lbl.header.frame_id = 'map'
            lbl.header.stamp = now_ros
            lbl.ns = 'rfid_labels'
            lbl.id = idx * 2 + 1
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = float(t['map_x'])
            lbl.pose.position.y = float(t['map_y'])
            lbl.pose.position.z = 0.48
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.22
            lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = 1.0, 1.0, 1.0, 1.0
            lbl.text = f"{t['tag_id']} [{t['station']}]\n({t['map_x']:.2f}, {t['map_y']:.2f})"
            ma.markers.append(lbl)

        self.pub_markers.publish(ma)

        # Yalnızca fiilen okunmuş etiketleri yayınla (okunmayan A-F harfleri gizli kalır)
        payload = json.dumps({'tags': tags, 'log': logs[-30:], 'total_hidden_tags': len(catalog)}, ensure_ascii=False)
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

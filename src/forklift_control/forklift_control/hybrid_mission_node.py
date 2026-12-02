#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Otonom Forklift Hibrit Navigasyon, A-B-C-D Sıralanabilir Görev Makinesi ve Güvenlik Düğümü

Özellikler:
- Dış YAML dosyasından (advanced_mission.yaml) okunan esnek A-B-C-D görev sıralayıcı
  (veya legacy_plc modunda klasik 3 paletli PLC görev akışı).
- 75 kg (50 kg yük + 25 kg platform) kapasiteli yerçekimi ileri beslemeli PID çatal kontrolü
  ve acil stop (E-Stop) sırasında hidrolik fren kilidi (yük düşürmez).
- Yolda engel algılandığında önce yavaşlama, durma, periyodik ikaz sesi, 2 sn sonra
  ön kameradan fotoğraflı "Engel Bildirimi" ve tam 15 sn dolduktan sonra (boş/yüklü)
  engelin etrafından güvenli dolaşma manevrası.
- İstasyon RFID doğrulama, 48V elektriksel telemetri (voltaj, akım, güç) ve dinamik map->odom TF.
"""

import base64
import heapq
import json
import math
import os
import time
import cv2
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float64MultiArray, String
from geometry_msgs.msg import Twist, Vector3, Pose, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Image, JointState
from tf2_ros import TransformBroadcaster
from forklift_interfaces.msg import QrDetection, RfidDetection, RobotStatus
from forklift_interfaces.srv import PlcCommand, SetRoute


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class HybridMissionNode(Node):
    STATE_LABELS = {
        RobotStatus.STATE_IDLE: 'Göreve hazır bekleme (idle)',
        RobotStatus.STATE_TASK_PROCESSING: 'Görev işleniyor / yükleme-boşaltma',
        RobotStatus.STATE_MOVING_UNLOADED: 'Yüksüz otonom hareket',
        RobotStatus.STATE_MOVING_LOADED: 'Yüklü otonom hareket',
        RobotStatus.STATE_WAITING_PLC_COMMAND: 'Kapı / otomasyon izni bekleniyor',
        RobotStatus.STATE_RETURNING_HOME: 'Başlangıç noktasına dönüş',
        RobotStatus.STATE_FAULT: 'Sistem hatası',
        RobotStatus.STATE_EMERGENCY_STOP: 'Acil stop devrede',
    }

    RIGHT_ZONE_NODES = {'q6', 'D4', 'D5', 'q9', 'C', 'B1', 'q8', 'B2', 'D6', 'q7', 'D', 'B3'}

    def __init__(self):
        super().__init__('hybrid_mission_node')

        self.declare_parameter('spawn_x', -5.2)
        self.declare_parameter('spawn_y', -2.15)
        self.declare_parameter('spawn_yaw', 1.57079632679)
        self.declare_parameter('publish_map_odom_tf', True)
        self.declare_parameter('auto_start_mission', True)
        self.declare_parameter('auto_chain_missions', True)
        self.declare_parameter('next_mission_delay_sec', 2.0)
        self.declare_parameter('mission_mode', 'advanced_abcd')
        self.declare_parameter('mission_config_file', '')
        self.declare_parameter('rated_payload_kg', 75.0)
        self.declare_parameter('max_linear_speed', 0.52)
        self.declare_parameter('docking_speed', 0.20)
        self.declare_parameter('max_angular_speed', 0.85)
        self.declare_parameter('position_tolerance_m', 0.035)
        self.declare_parameter('heading_tolerance_deg', 2.0)
        self.declare_parameter('battery_drain_per_sec', 0.05)
        self.declare_parameter('low_battery_threshold', 20.0)
        self.declare_parameter('plc_timeout_sec', 5.0)
        self.declare_parameter('obstacle_wait_before_bypass_sec', 15.0)
        self.declare_parameter('obstacle_snapshot_delay_sec', 2.0)
        self.declare_parameter('warning_beep_interval_sec', 2.0)

        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        self.publish_map_odom_tf = bool(self.get_parameter('publish_map_odom_tf').value)
        self.auto_start = bool(self.get_parameter('auto_start_mission').value)
        self.auto_chain_missions = bool(self.get_parameter('auto_chain_missions').value)
        self.next_mission_delay_sec = float(self.get_parameter('next_mission_delay_sec').value)
        self.mission_mode = str(self.get_parameter('mission_mode').value).strip()
        self.mission_config_file = str(self.get_parameter('mission_config_file').value).strip()
        self.rated_payload_kg = float(self.get_parameter('rated_payload_kg').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.dock_v = float(self.get_parameter('docking_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.pos_tol = float(self.get_parameter('position_tolerance_m').value)
        self.yaw_tol_rad = math.radians(float(self.get_parameter('heading_tolerance_deg').value))
        self.battery_drain = float(self.get_parameter('battery_drain_per_sec').value)
        self.low_batt_thresh = float(self.get_parameter('low_battery_threshold').value)
        self.plc_timeout_sec = float(self.get_parameter('plc_timeout_sec').value)
        self.bypass_wait_limit = float(self.get_parameter('obstacle_wait_before_bypass_sec').value)
        self.snapshot_delay_sec = float(self.get_parameter('obstacle_snapshot_delay_sec').value)
        self.beep_interval_sec = float(self.get_parameter('warning_beep_interval_sec').value)

        # Fabrika topolojik düğüm ağı (A, B, C, D istasyonları + kapı koridoru)
        self.nodes = {
            'START':      (-5.20, -2.15,  1.570796),
            'START_PICK': (-5.20, -2.87,  1.570796),
            'CHARGER':    (-6.15, -2.15,  1.570796),
            'q1':         (-5.20, -1.55,  1.570796),
            'D1':         (-5.20, -1.00,  0.000000),
            'D2':         (-3.60, -1.00,  0.000000),
            'D3':         (-2.00, -1.00,  0.000000),
            'q2':         (-5.20,  1.00, -1.570796),
            'A':          (-5.20,  2.50, -1.570796),
            'A1':         (-5.20,  2.50, -1.570796),
            'q3':         (-3.60,  1.00, -1.570796),
            'B_VISIT':    (-3.60,  1.90, -1.570796),
            'B':          (-3.60,  2.50, -1.570796),
            'A2':         (-3.60,  2.50, -1.570796),
            'q4':         (-2.00,  1.00, -1.570796),
            'A3':         (-2.00,  2.50, -1.570796),
            'q5':         (-1.30, -1.00,  0.000000),
            'q6':         ( 1.30, -1.00,  0.000000),
            'D4':         ( 2.20, -1.00,  0.000000),
            'D5':         ( 2.20,  2.20,  0.000000),
            'q9':         ( 3.70,  2.20,  3.141593),
            'C':          ( 5.20,  2.20,  3.141593),
            'B1':         ( 5.20,  2.20,  3.141593),
            'q8':         ( 3.70, -1.00,  3.141593),
            'B2':         ( 5.20, -1.00,  3.141593),
            'D6':         ( 2.20, -3.20,  0.000000),
            'q7':         ( 3.70, -3.20,  3.141593),
            'D':          ( 5.20, -3.20,  3.141593),
            'B3':         ( 5.20, -3.20,  3.141593),
        }

        self.edges = {
            'START':      ['q1', 'START_PICK', 'CHARGER'],
            'START_PICK': ['START'],
            'CHARGER':    ['START'],
            'q1':         ['START', 'D1'],
            'D1':         ['q1', 'q2', 'D2'],
            'q2':         ['D1', 'A', 'A1'],
            'A':          ['q2'],
            'A1':         ['q2'],
            'D2':         ['D1', 'q3', 'D3'],
            'q3':         ['D2', 'B_VISIT', 'A2'],
            'B_VISIT':    ['q3', 'B'],
            'B':          ['B_VISIT'],
            'A2':         ['q3'],
            'D3':         ['D2', 'q4', 'q5'],
            'q4':         ['D3', 'A3'],
            'A3':         ['q4'],
            'q5':         ['D3', 'q6'],
            'q6':         ['q5', 'D4'],
            'D4':         ['q6', 'D5', 'q8', 'D6'],
            'D5':         ['D4', 'q9'],
            'q9':         ['D5', 'C', 'B1'],
            'C':          ['q9'],
            'B1':         ['q9'],
            'q8':         ['D4', 'B2'],
            'B2':         ['q8'],
            'D6':         ['D4', 'q7'],
            'q7':         ['D6', 'D', 'B3'],
            'D':          ['q7'],
            'B3':         ['q7'],
        }

        # Çatal (-X) yönünde geri yanaşma yapılan hassas kollar
        self.reverse_dock_segments = {
            ('START', 'START_PICK'),
            ('q2', 'A'), ('q2', 'A1'),
            ('q3', 'B_VISIT'), ('B_VISIT', 'B'), ('q3', 'A2'),
            ('q4', 'A3'),
            ('q9', 'C'), ('q9', 'B1'),
            ('q8', 'B2'),
            ('q7', 'D'), ('q7', 'B3'),
        }

        # Durum değişkenleri
        self.state_id = RobotStatus.STATE_IDLE
        self.prev_state_before_stop = RobotStatus.STATE_IDLE
        self.manual_switch_active = False
        self.emergency_stop_active = False
        self.obstacle_detected = False
        self.obstacle_slow = False
        self.min_obstacle_dist = 15.0
        self.side_left_clear = 15.0
        self.side_right_clear = 15.0

        self.is_loaded = False
        self.battery_pct = 100.0
        self.pack_voltage_v = 52.0
        self.pack_current_a = 2.4
        self.going_to_charger = False
        self.load_delivered_flag = False

        self.pickup_target = ''
        self.dropoff_target = ''
        self.expected_dropoff_station = ''
        self.carried_rfid_tag = ''
        self.current_node = 'START'
        self.active_route = []
        self.route_index = 0
        self.segment_start_xy = (self.spawn_x, self.spawn_y)
        self.goal_yaw_override = None

        # İleri seviye sıralı görev akışı
        self.mission_steps = []
        self.step_index = 0
        self.active_step = None
        self.sub_goal_after_door = None
        self.door_cross_dir = None  # ('q5', 'q6') veya ('q6', 'q5')

        self.phase = 'IDLE'
        self.phase_timer = 0.0
        self.door_open_confirmed = False
        self.completed_missions = 0
        self.mission_start_time = time.monotonic()

        # 15 sn engel bekleme, ikaz sesi, kamera bildirimi ve dolaşma durumu
        self.obstacle_wait_sec = 0.0
        self.last_beep_wait_sec = -10.0
        self.warning_sound_active = False
        self.snapshot_sent_for_stop = False
        self.recent_alert_positions = []  # [(x, y, wall_t), ...]
        self.alert_counter = 0

        self.bypass_active = False
        self.bypass_waypoints = []
        self.bypass_index = 0
        self.bypass_seg_start = (self.spawn_x, self.spawn_y)
        self.bypass_cooldown_until = 0.0

        # Yumuşak hızlanma ve yeniden bağlanma rampası
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.resume_ramp_until = 0.0

        self.bridge = CvBridge()
        self.latest_front_bgr = None

        # Odometri ve çatal kontrol durumu
        self.odom_received = False
        self.loc_odom_received = False
        self.wheel_ox = 0.0
        self.wheel_oy = 0.0
        self.wheel_oyaw = 0.0
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.fork_pos = 0.0
        self.fork_vel = 0.0
        self.fork_cmd_pos = 0.0
        self.fork_err_int = 0.0
        self.target_fork_height = 0.0
        self.estop_fork_hold_pos = 0.0
        self.last_fork_effort = 0.0

        self.robot_x = self.spawn_x
        self.robot_y = self.spawn_y
        self.robot_yaw = self.spawn_yaw
        self.cross_track_error_m = 0.0
        self.goal_pos_error_m = 0.0
        self.goal_yaw_error_deg = 0.0

        self.line_lat_err = 0.0
        self.line_yaw_err = 0.0
        self.line_valid = False

        self.last_qr_id = 'YOK'
        self.last_qr_pose = Pose()
        self.last_rfid_tag = ''
        self.last_rfid_station = ''
        self.station_rfid_seen = {}

        self.plc_connected = False
        self.last_plc_tx = 'Hazır'
        self.last_plc_rx = 'Başlatılıyor...'
        self.pending_plc_future = None
        self.plc_req_start_time = time.monotonic()

        self._load_advanced_mission_config()

        # Yayıncılar
        self.tf_broadcaster = TransformBroadcaster(self)
        self.pub_cmd_vel = self.create_publisher(
            Twist, '/diff_drive_controller/cmd_vel_unstamped', 10)
        self.pub_fork = self.create_publisher(
            Float64MultiArray, '/fork_lift_controller/commands', 10)
        self.pub_status = self.create_publisher(RobotStatus, '/robot/status', 10)
        self.pub_path = self.create_publisher(Path, '/mission/active_path', 5)
        self.pub_warning = self.create_publisher(String, '/safety/warning_sound', 10)
        self.pub_obs_alert = self.create_publisher(String, '/safety/obstacle_alert', 10)
        self.pub_bypass_evt = self.create_publisher(String, '/safety/bypass_event', 10)
        self.pub_dropoff_chk = self.create_publisher(String, '/safety/dropoff_check', 10)
        self.pub_electrical = self.create_publisher(String, '/robot/electrical', 10)

        # Abonelikler
        self.create_subscription(Odometry, '/localization/odom', self.loc_odom_cb, 20)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.odom_cb, 20)
        self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 20)
        self.create_subscription(QrDetection, '/perception/qr_detection', self.qr_cb, 10)
        self.create_subscription(RfidDetection, '/rfid/detection', self.rfid_cb, 20)
        self.create_subscription(Vector3, '/perception/line_error', self.line_cb, 10)
        self.create_subscription(Bool, '/safety/obstacle_stop', self.obstacle_cb, 10)
        self.create_subscription(Bool, '/safety/obstacle_slow', self.obstacle_slow_cb, 10)
        self.create_subscription(Float32, '/safety/min_obstacle_distance', self.obstacle_dist_cb, 10)
        self.create_subscription(Vector3, '/safety/side_clearances', self.side_clear_cb, 10)
        self.create_subscription(String, '/safety/obstacle_cleared', self.obstacle_cleared_cb, 10)
        self.create_subscription(Image, '/front_camera/image_raw', self.front_cam_cb, 5)

        self.create_subscription(Bool, '/hardware/mode_switch', self.mode_switch_cb, 10)
        self.create_subscription(Bool, '/hardware/emergency_stop', self.estop_cb, 10)
        self.create_subscription(Twist, '/gui/manual_cmd_vel', self.manual_vel_cb, 10)
        self.create_subscription(Bool, '/gui/start_mission', self.start_cmd_cb, 10)
        self.create_subscription(Float32, '/gui/set_battery', self.set_battery_cb, 10)
        self.create_subscription(Float32, '/gui/fork_target_height', self.gui_fork_cb, 10)
        self.create_subscription(String, '/mission/set_sequence', self.set_sequence_cb, 10)

        self.cli_plc = self.create_client(PlcCommand, '/plc/command')
        self.srv_route = self.create_service(SetRoute, '/mission/set_route', self.set_route_cb)

        self.control_dt = 0.05
        self.elec_tick = 0
        self.start_delay_counter = 0
        self.timer_control = self.create_timer(self.control_dt, self.control_loop)

        self.get_logger().info(
            f'Görev ve navigasyon düğümü hazır (mod: {self.mission_mode}, '
            f'adım sayısı: {len(self.mission_steps)}, kapasite: {self.rated_payload_kg:.0f} kg).'
        )

    def _load_advanced_mission_config(self):
        cfg_path = self.mission_config_file
        if not cfg_path:
            try:
                cfg_path = os.path.join(
                    get_package_share_directory('forklift_bringup'),
                    'config', 'advanced_mission.yaml'
                )
            except Exception:
                cfg_path = ''
        if cfg_path and os.path.isfile(cfg_path):
            try:
                with open(cfg_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                if 'rated_payload_kg' in data:
                    self.rated_payload_kg = float(data['rated_payload_kg'])
                steps = data.get('steps', [])
                if steps:
                    self.mission_steps = list(steps)
                    return
            except Exception as exc:
                self.get_logger().warn(f'Görev konfigürasyonu okunamadı ({cfg_path}): {exc}')

        self.mission_steps = [
            {'stage': 1, 'label': 'Aşama 1: A Ziyareti', 'action': 'visit', 'station': 'A'},
            {'stage': 1, 'label': 'Aşama 1: B Ziyareti', 'action': 'visit', 'station': 'B_VISIT'},
            {'stage': 1, 'label': 'Aşama 1: C Ziyareti', 'action': 'visit', 'station': 'C'},
            {'stage': 1, 'label': 'Aşama 1: D Ziyareti', 'action': 'visit', 'station': 'D'},
            {'stage': 1, 'label': 'Aşama 1: Başlangıç Dönüşü', 'action': 'visit', 'station': 'START'},
            {'stage': 2, 'label': 'Aşama 2: Başlangıçtan Yük Al', 'action': 'pickup', 'station': 'START_PICK', 'expected_dropoff': 'C', 'expected_rfid': 'RFID-ST-START'},
            {'stage': 2, 'label': 'Aşama 2: A Üzerinden Geçiş', 'action': 'visit', 'station': 'A'},
            {'stage': 2, 'label': 'Aşama 2: C Noktasına Bırak', 'action': 'dropoff', 'station': 'C', 'expected_rfid': 'RFID-ST-C'},
            {'stage': 3, 'label': 'Aşama 3: B Noktasından Al', 'action': 'pickup', 'station': 'B', 'expected_dropoff': 'D', 'expected_rfid': 'RFID-ST-B'},
            {'stage': 3, 'label': 'Aşama 3: D Noktasına Bırak', 'action': 'dropoff', 'station': 'D', 'expected_rfid': 'RFID-ST-D'},
            {'stage': 3, 'label': 'Aşama 3: Başlangıç Dönüşü', 'action': 'visit', 'station': 'START'},
        ]

    def set_sequence_cb(self, msg: String):
        """Dışarıdan JSON ile yeni istasyon görev sırası yükleme."""
        try:
            data = json.loads(msg.data)
            steps = data.get('steps', data) if isinstance(data, dict) else data
            if isinstance(steps, list) and steps:
                self.mission_steps = steps
                self.step_index = 0
                self.get_logger().info(f'Yeni görev sırası yüklendi ({len(steps)} adım).')
        except Exception as exc:
            self.get_logger().warn(f'Geçersiz görev sırası JSON verisi: {exc}')

    # =========================================================================
    # DIJKSTRA EN KISA ROTA HESAPLAMA
    # =========================================================================
    def compute_optimal_route(self, start_node: str, goal_node: str):
        if start_node not in self.nodes or goal_node not in self.nodes:
            return []
        if start_node == goal_node:
            return [start_node]

        pq = [(0.0, start_node, [start_node])]
        visited = {}

        while pq:
            cost, curr, path = heapq.heappop(pq)
            if curr == goal_node:
                return path
            if curr in visited and visited[curr] <= cost:
                continue
            visited[curr] = cost
            x1, y1, _ = self.nodes[curr]
            for nxt in self.edges.get(curr, []):
                x2, y2, _ = self.nodes[nxt]
                step_cost = math.hypot(x2 - x1, y2 - y1)
                heapq.heappush(pq, (cost + step_cost, nxt, path + [nxt]))
        return []

    def assign_route(self, start_node: str, goal_node: str, final_yaw=None):
        route = self.compute_optimal_route(start_node, goal_node)
        self.active_route = route
        self.route_index = 1 if len(route) > 1 else 0
        self.segment_start_xy = (self.robot_x, self.robot_y)
        self.goal_yaw_override = final_yaw
        self.publish_ros_path(route)
        self.get_logger().info(f'Rota planlandı ({start_node} -> {goal_node}): {" -> ".join(route)}')

    def publish_ros_path(self, route):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        for n in route:
            nx, ny, _ = self.nodes[n]
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(nx)
            ps.pose.position.y = float(ny)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.pub_path.publish(path_msg)

    def is_in_right_zone(self) -> bool:
        return (self.current_node in self.RIGHT_ZONE_NODES) or (self.robot_x > 0.0)

    # =========================================================================
    # SENSÖR VE ARAYÜZ GERİ ÇAĞIRMALARI
    # =========================================================================
    def loc_odom_cb(self, msg: Odometry):
        self.loc_odom_received = True
        self.odom_received = True
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.robot_yaw = normalize_angle(euler_from_quaternion(q.x, q.y, q.z, q.w))

    def joint_state_cb(self, msg: JointState):
        if 'fork_lift_joint' in msg.name:
            idx = msg.name.index('fork_lift_joint')
            if idx < len(msg.position):
                self.fork_pos = float(msg.position[idx])
            if idx < len(msg.velocity):
                self.fork_vel = float(msg.velocity[idx])

    def odom_cb(self, msg: Odometry):
        self.odom_received = True
        ox = float(msg.pose.pose.position.x)
        oy = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        oyaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        self.wheel_ox = ox
        self.wheel_oy = oy
        self.wheel_oyaw = oyaw
        self.linear_speed = float(msg.twist.twist.linear.x)
        self.angular_speed = float(msg.twist.twist.angular.z)

        if not self.loc_odom_received:
            c = math.cos(self.spawn_yaw)
            s = math.sin(self.spawn_yaw)
            self.robot_x = self.spawn_x + ox * c - oy * s
            self.robot_y = self.spawn_y + ox * s + oy * c
            self.robot_yaw = normalize_angle(self.spawn_yaw + oyaw)

        if self.publish_map_odom_tf and 'slam_toolbox' not in self.get_node_names():
            dyaw = normalize_angle(self.robot_yaw - oyaw)
            cd = math.cos(dyaw)
            sd = math.sin(dyaw)
            tx = self.robot_x - (ox * cd - oy * sd)
            ty = self.robot_y - (ox * sd + oy * cd)

            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'map'
            t.child_frame_id = 'odom'
            t.transform.translation.x = tx
            t.transform.translation.y = ty
            t.transform.translation.z = 0.0
            t.transform.rotation.z = math.sin(dyaw * 0.5)
            t.transform.rotation.w = math.cos(dyaw * 0.5)
            self.tf_broadcaster.sendTransform(t)

    def qr_cb(self, msg: QrDetection):
        if msg.qr_id != self.last_qr_id:
            p = msg.pose_in_camera.position
            self.get_logger().info(
                f'QR okundu: {msg.qr_id} (kamera konumu: {p.x:.2f}, {p.y:.2f}, {p.z:.2f} m)'
            )
        self.last_qr_id = msg.qr_id
        self.last_qr_pose = msg.pose_in_camera

    def rfid_cb(self, msg: RfidDetection):
        self.last_rfid_tag = msg.tag_id
        self.last_rfid_station = msg.active_node
        if msg.active_node:
            self.station_rfid_seen[msg.active_node] = msg.tag_id

    def line_cb(self, msg: Vector3):
        self.line_lat_err = msg.x
        self.line_yaw_err = msg.y
        self.line_valid = (msg.z > 0.5)

    def obstacle_cb(self, msg: Bool):
        self.obstacle_detected = bool(msg.data)

    def obstacle_slow_cb(self, msg: Bool):
        self.obstacle_slow = bool(msg.data)

    def obstacle_dist_cb(self, msg: Float32):
        self.min_obstacle_dist = float(msg.data)

    def side_clear_cb(self, msg: Vector3):
        self.side_left_clear = float(msg.x)
        self.side_right_clear = float(msg.y)

    def front_cam_cb(self, msg: Image):
        try:
            self.latest_front_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            pass

    def mode_switch_cb(self, msg: Bool):
        self.manual_switch_active = bool(msg.data)
        mode_str = 'MANUEL' if self.manual_switch_active else 'OTOMATİK'
        self.get_logger().info(f'Mod anahtarı değişti: {mode_str}')
        if self.manual_switch_active:
            self.stop_robot()

    def estop_cb(self, msg: Bool):
        if msg.data and not self.emergency_stop_active:
            self.emergency_stop_active = True
            self.prev_state_before_stop = self.state_id
            self.estop_fork_hold_pos = max(0.0, min(0.18, self.fork_pos))
            self.state_id = RobotStatus.STATE_EMERGENCY_STOP
            self.stop_robot()
            self.get_logger().error(
                f'Acil stop basıldı; sürüş kesildi, çatal {self.estop_fork_hold_pos*100:.1f} cm yüksekliğinde kilitlendi.'
            )
        elif not msg.data and self.emergency_stop_active:
            self.emergency_stop_active = False
            self.fork_cmd_pos = max(0.0, min(0.18, self.fork_pos))
            self.plc_req_start_time = time.monotonic()
            self.state_id = self.prev_state_before_stop
            self.get_logger().info('Acil stop kaldırıldı, güvenli duruma dönüldü.')

    def manual_vel_cb(self, msg: Twist):
        if self.emergency_stop_active:
            self.stop_robot()
            return
        if not self.manual_switch_active:
            return
        self.pub_cmd_vel.publish(msg)

    def start_cmd_cb(self, msg: Bool):
        if (msg.data and self.odom_received and not self.emergency_stop_active and
                self.phase in ('IDLE', 'COMPLETED', 'ALL_COMPLETED', 'WAIT_NEXT_MISSION')):
            self.mission_start_time = time.monotonic()
            self.plc_req_start_time = time.monotonic()
            self.load_delivered_flag = False
            self.pending_plc_future = None
            if self.mission_mode == 'advanced_abcd':
                self.step_index = 0
                self.phase = 'ADV_NEXT_STEP'
            else:
                self.phase = 'REQUEST_PLC_TASK'
            self.state_id = RobotStatus.STATE_TASK_PROCESSING

    def set_battery_cb(self, msg: Float32):
        self.battery_pct = max(0.0, min(100.0, float(msg.data)))
        self.get_logger().info(f'Batarya seviyesi güncellendi: %{self.battery_pct:.1f}')

    def gui_fork_cb(self, msg: Float32):
        if self.manual_switch_active and not self.emergency_stop_active:
            self.command_fork_height(max(0.0, min(0.18, float(msg.data))))

    def set_route_cb(self, request: SetRoute.Request, response: SetRoute.Response):
        wps = list(request.waypoint_ids)
        for wp in wps:
            if wp not in self.nodes:
                response.success = False
                response.message = f'Tanımsız istasyon adı: {wp}'
                response.total_distance_m = 0.0
                return response

        full_route = []
        total_dist = 0.0
        for i in range(len(wps) - 1):
            sub = self.compute_optimal_route(wps[i], wps[i + 1])
            if not sub:
                response.success = False
                response.message = f'{wps[i]} -> {wps[i+1]} arasında geçerli yol bulunamadı.'
                return response
            full_route.extend(sub[1:] if full_route else sub)

        for i in range(len(full_route) - 1):
            x1, y1, _ = self.nodes[full_route[i]]
            x2, y2, _ = self.nodes[full_route[i + 1]]
            total_dist += math.hypot(x2 - x1, y2 - y1)

        self.publish_ros_path(full_route)
        response.success = True
        response.message = f'Rota ({request.route_name}) oluşturuldu: {" -> ".join(full_route)}'
        response.total_distance_m = float(total_dist)
        return response

    # =========================================================================
    # ÇATAL, PLC, ELEKTRİKSEL TELEMETRİ VE ENGEL BİLDİRİMİ
    # =========================================================================
    def stop_robot(self):
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.pub_cmd_vel.publish(Twist())

    def publish_ramped_cmd(self, target_v: float, target_w: float):
        """Boş ve yüklü limitlere uygun, ani hız/yön sıçramasını önleyen hız rampası."""
        gentle = (time.monotonic() < self.resume_ramp_until)
        if self.is_loaded:
            acc_v = 0.28 if gentle else 0.45
            acc_w = 0.72 if gentle else 1.15
        else:
            acc_v = 0.36 if gentle else 0.70
            acc_w = 0.95 if gentle else 1.65

        dv = target_v - self.last_cmd_v
        # Frenleme (0'a yaklaşma) hızlanmadan daha hızlı tepki versin
        max_dv = (acc_v * (2.5 if abs(target_v) < abs(self.last_cmd_v) else 1.0)) * self.control_dt
        if abs(dv) <= max_dv:
            v = target_v
        else:
            v = self.last_cmd_v + math.copysign(max_dv, dv)

        dw = target_w - self.last_cmd_w
        max_dw = (acc_w * (2.2 if abs(target_w) < abs(self.last_cmd_w) else 1.0)) * self.control_dt
        if abs(dw) <= max_dw:
            w = target_w
        else:
            w = self.last_cmd_w + math.copysign(max_dw, dw)

        self.last_cmd_v = float(v)
        self.last_cmd_w = float(w)
        cmd = Twist()
        cmd.linear.x = self.last_cmd_v
        cmd.angular.z = self.last_cmd_w
        self.pub_cmd_vel.publish(cmd)

    def rejoin_active_route_forward(self, allow_skip: bool = True):
        """Mevcut (x, y, yaw) konumunu ana rotadaki en yakın ileri düğüme projekte eder."""
        if not self.active_route:
            return
        if allow_skip:
            while self.route_index < len(self.active_route) - 1:
                wp_name = self.active_route[self.route_index]
                # PLC kapı düğümleri asla atlanmaz
                if wp_name in ('q5', 'q6'):
                    break
                nxt_name = self.active_route[self.route_index + 1]
                wx, wy, _ = self.nodes[wp_name]
                nx2, ny2, _ = self.nodes[nxt_name]
                seg_dx = nx2 - wx
                seg_dy = ny2 - wy
                seg_len = math.hypot(seg_dx, seg_dy)
                d_cur = math.hypot(wx - self.robot_x, wy - self.robot_y)
                d_nxt = math.hypot(nx2 - self.robot_x, ny2 - self.robot_y)
                if seg_len > 1e-3:
                    proj = ((self.robot_x - wx) * seg_dx + (self.robot_y - wy) * seg_dy) / seg_len
                    yaw_to_wp = abs(normalize_angle(math.atan2(wy - self.robot_y, wx - self.robot_x) - self.robot_yaw))
                    yaw_to_nxt = abs(normalize_angle(math.atan2(ny2 - self.robot_y, nx2 - self.robot_x) - self.robot_yaw))
                    backward_wp = (yaw_to_wp > math.radians(105.0) and yaw_to_nxt < math.radians(85.0) and d_nxt < seg_len + 0.35)
                    if proj >= -0.25 or d_cur < 0.70 or backward_wp:
                        self.current_node = wp_name
                        self.route_index += 1
                        continue
                break
        self.segment_start_xy = (self.robot_x, self.robot_y)
        self.resume_ramp_until = time.monotonic() + 1.6

    def obstacle_cleared_cb(self, msg: String):
        """Panelden veya sahneden engel kaldırıldığında bekleme/bypass durumunu anında temizler."""
        ox, oy = None, None
        try:
            payload = json.loads(msg.data)
            ox = payload.get('x')
            oy = payload.get('y')
        except Exception:
            pass

        was_bypass = self.bypass_active
        was_waiting = (self.obstacle_wait_sec > 0.0 or self.warning_sound_active or self.obstacle_detected)

        self.obstacle_detected = False
        self.obstacle_slow = False
        self.obstacle_wait_sec = 0.0
        self.last_beep_wait_sec = -10.0
        self.snapshot_sent_for_stop = False
        self.publish_warning_sound(False)

        if ox is not None and oy is not None:
            try:
                fx, fy = float(ox), float(oy)
                self.recent_alert_positions = [
                    (px, py, pt) for (px, py, pt) in self.recent_alert_positions
                    if math.hypot(px - fx, py - fy) > 0.85
                ]
            except Exception:
                pass

        if was_bypass:
            self.bypass_active = False
            self.bypass_waypoints = []
            self.bypass_index = 0
            self.bypass_cooldown_until = time.monotonic() + 1.2
            self.rejoin_active_route_forward(allow_skip=True)
            self.get_logger().info(
                'Engel kaldırıldı; geçici dolaşma iptal edilip ana rotadaki ileri düğüme yumuşak bağlanılıyor.'
            )
        elif was_waiting:
            self.rejoin_active_route_forward(allow_skip=False)
            self.get_logger().info(
                'Engel kaldırıldı; bekleme sayacı ve ikaz sıfırlandı, rotaya yumuşak devam ediliyor.'
            )

    def command_fork_height(self, height_m: float):
        self.target_fork_height = max(0.0, min(0.18, float(height_m)))
        self.update_fork_effort_control()

    def update_fork_effort_control(self, hold_pos=None):
        """75 kg yük kapasiteli, hidrolik E-Stop kilitli kapalı çevrim PID çatal kontrolü."""
        if hold_pos is not None:
            target_pos = max(0.0, min(0.18, float(hold_pos)))
            self.fork_cmd_pos = target_pos
        else:
            target_pos = self.target_fork_height
            max_step = 0.15 * self.control_dt
            diff = target_pos - self.fork_cmd_pos
            if abs(diff) <= max_step:
                self.fork_cmd_pos = target_pos
            else:
                self.fork_cmd_pos += math.copysign(max_step, diff)

        if target_pos <= 0.005 and self.fork_pos <= 0.005:
            self.fork_err_int = 0.0
            effort = 0.0
        else:
            err = self.fork_cmd_pos - self.fork_pos
            self.fork_err_int = max(-0.5, min(0.5, self.fork_err_int + err * self.control_dt))
            if target_pos <= 0.005:
                ff = 0.0
            elif self.is_loaded or self.phase in ('PICKING_UP', 'ADV_PICKING_UP'):
                ff = (10.0 + self.rated_payload_kg) * 9.81
            else:
                ff = 100.0
            effort = ff + 2400.0 * err + 700.0 * self.fork_err_int - 150.0 * self.fork_vel
            effort = max(-500.0, min(2100.0, effort))

        self.last_fork_effort = float(effort)
        msg = Float64MultiArray()
        msg.data = [self.last_fork_effort]
        self.pub_fork.publish(msg)

    def publish_electrical_telemetry(self):
        """48V LiFePO4 batarya paketi voltaj, akım ve güç hesabı."""
        base_a = 2.4
        load_factor = 1.65 if self.is_loaded else 1.0
        traction_a = (abs(self.linear_speed) * 24.0 + abs(self.angular_speed) * 6.0) * load_factor
        lift_a = max(0.0, self.last_fork_effort / 38.0) if abs(self.fork_vel) > 0.01 else (
            1.8 if self.fork_pos > 0.05 else 0.0
        )
        if self.phase == 'CHARGING':
            self.pack_current_a = -18.0
        elif self.emergency_stop_active:
            self.pack_current_a = 1.8
        else:
            self.pack_current_a = round(base_a + traction_a + lift_a, 2)

        soc = max(0.0, min(100.0, self.battery_pct)) / 100.0
        v_oc = 44.0 + 8.8 * soc
        self.pack_voltage_v = round(max(42.0, v_oc - self.pack_current_a * 0.045), 2)
        power_w = round(self.pack_voltage_v * max(0.0, self.pack_current_a), 1)

        payload = {
            'voltage_v': self.pack_voltage_v,
            'current_a': round(self.pack_current_a, 2),
            'power_w': power_w,
            'battery_pct': round(self.battery_pct, 1),
            'rated_payload_kg': self.rated_payload_kg,
            'charging': (self.phase == 'CHARGING'),
        }
        self.pub_electrical.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def publish_warning_sound(self, active: bool):
        payload = {
            'active': bool(active),
            'type': 'OBSTACLE_BEEP' if active else 'CLEAR',
            'elapsed_sec': round(self.obstacle_wait_sec, 1),
            'wait_limit_sec': self.bypass_wait_limit,
            'remaining_sec': round(max(0.0, self.bypass_wait_limit - self.obstacle_wait_sec), 1),
            'is_loaded': bool(self.is_loaded),
            'freq_hz': 880,
            'timestamp': time.strftime('%H:%M:%S'),
        }
        self.pub_warning.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.warning_sound_active = bool(active)

    def publish_obstacle_camera_alert(self):
        """Engel önünde kısa sabit bekleme sonrası ön kamera fotoğrafıyla tekil bildirim üret."""
        obs_dist = max(0.20, min(3.0, self.min_obstacle_dist))
        ox = self.robot_x + (0.20 + obs_dist) * math.cos(self.robot_yaw)
        oy = self.robot_y + (0.20 + obs_dist) * math.sin(self.robot_yaw)
        now_t = time.monotonic()

        # Aynı engelde mükerrer bildirim yağmurunu önle
        self.recent_alert_positions = [
            (px, py, pt) for (px, py, pt) in self.recent_alert_positions if (now_t - pt) < 45.0
        ]
        for (px, py, _) in self.recent_alert_positions:
            if math.hypot(ox - px, oy - py) < 0.65:
                return
        self.recent_alert_positions.append((ox, oy, now_t))

        img_b64 = ''
        if self.latest_front_bgr is not None:
            try:
                small = cv2.resize(self.latest_front_bgr, (384, 288))
                cv2.putText(
                    small,
                    f'ENGEL ({ox:.2f}, {oy:.2f})m | {obs_dist:.2f}m',
                    (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 255), 2, cv2.LINE_AA
                )
                ok, buf = cv2.imencode('.jpg', small, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
                if ok:
                    img_b64 = base64.b64encode(buf.tobytes()).decode('ascii')
            except Exception:
                pass

        self.alert_counter += 1
        alert = {
            'alert_id': self.alert_counter,
            'title': 'Engel Bildirimi',
            'x': round(ox, 2),
            'y': round(oy, 2),
            'distance_m': round(obs_dist, 2),
            'is_loaded': bool(self.is_loaded),
            'active_node': self.current_node,
            'timestamp': time.strftime('%H:%M:%S'),
            'image_b64': img_b64,
        }
        self.pub_obs_alert.publish(String(data=json.dumps(alert, ensure_ascii=False)))
        self.get_logger().warn(
            f'Engel bildirimi gönderildi (#{self.alert_counter}): '
            f'konum ({ox:.2f}, {oy:.2f}) m, mesafe {obs_dist:.2f} m.'
        )

    def start_obstacle_bypass(self):
        """15 saniye bekledikten sonra engelin açık tarafından güvenli dolaşma rotası kur."""
        # Açık tarafı yan LiDAR boşluğu + arena sınır kontrolüne göre seç
        fwd_x = math.cos(self.robot_yaw)
        fwd_y = math.sin(self.robot_yaw)
        left_nx, left_ny = -fwd_y, fwd_x
        right_nx, right_ny = fwd_y, -fwd_x

        d_lat = 0.95
        d_fwd = max(1.25, min(2.0, self.min_obstacle_dist + 1.15))

        def side_score(nx, ny, lidar_clear):
            tx = self.robot_x + d_lat * nx
            ty = self.robot_y + d_lat * ny
            if tx < -6.35 or tx > 6.35 or ty < -3.95 or ty > 3.95:
                return -10.0
            # Orta bölme duvarı y > -0.35 veya y < -1.65 bölgesinde x in [-0.75, 0.75] engellidir
            if abs(tx) < 0.75 and (ty > -0.35 or ty < -1.65):
                return -10.0
            return lidar_clear

        l_score = side_score(left_nx, left_ny, self.side_left_clear)
        r_score = side_score(right_nx, right_ny, self.side_right_clear)
        use_left = (l_score >= r_score)
        nx, ny = (left_nx, left_ny) if use_left else (right_nx, right_ny)
        side_name = 'sol' if use_left else 'sağ'

        p1 = (
            max(-6.3, min(6.3, self.robot_x + d_lat * nx)),
            max(-3.9, min(3.9, self.robot_y + d_lat * ny)),
        )
        p2 = (
            max(-6.3, min(6.3, p1[0] + d_fwd * fwd_x)),
            max(-3.9, min(3.9, p1[1] + d_fwd * fwd_y)),
        )
        p3 = (
            max(-6.3, min(6.3, self.robot_x + d_fwd * fwd_x)),
            max(-3.9, min(3.9, self.robot_y + d_fwd * fwd_y)),
        )

        evt = {
            'wait_sec': round(self.obstacle_wait_sec, 2),
            'side': side_name,
            'is_loaded': bool(self.is_loaded),
            'start_x': round(self.robot_x, 2),
            'start_y': round(self.robot_y, 2),
            'timestamp': time.strftime('%H:%M:%S'),
        }
        self.pub_bypass_evt.publish(String(data=json.dumps(evt, ensure_ascii=False)))

        self.bypass_active = True
        self.bypass_waypoints = [p1, p2, p3]
        self.bypass_index = 0
        self.bypass_seg_start = (self.robot_x, self.robot_y)
        self.publish_warning_sound(False)
        self.obstacle_wait_sec = 0.0
        self.last_beep_wait_sec = -10.0
        self.snapshot_sent_for_stop = False

        self.get_logger().warn(
            f'15 sn bekleme tamamlandı; engelin {side_name} tarafından dolaşılıyor '
            f'({"yüklü" if self.is_loaded else "boş"} mod).'
        )

    def execute_bypass_step(self) -> bool:
        if self.bypass_index >= len(self.bypass_waypoints):
            self.bypass_active = False
            self.bypass_waypoints = []
            self.rejoin_active_route_forward(allow_skip=True)
            self.bypass_cooldown_until = time.monotonic() + 2.0
            self.get_logger().info('Engel başarıyla aşıldı, ana rotaya yumuşak dönülüyor.')
            return True

        tx, ty = self.bypass_waypoints[self.bypass_index]
        dx = tx - self.robot_x
        dy = ty - self.robot_y
        dist = math.hypot(dx, dy)
        if dist <= 0.10:
            self.bypass_seg_start = (tx, ty)
            self.bypass_index += 1
            return False

        desired_yaw = math.atan2(dy, dx)
        heading_err = normalize_angle(desired_yaw - self.robot_yaw)
        max_w_eff = 0.50 if self.is_loaded else 0.70
        if abs(heading_err) > 0.25:
            target_v = 0.0
            target_w = max(-max_w_eff, min(max_w_eff, 1.8 * heading_err))
        else:
            # Yön dolaşma hedefine bakarken yeni bir engel varsa dur
            if self.obstacle_detected and self.min_obstacle_dist < 0.35:
                self.stop_robot()
                return False
            spd = 0.20 if self.is_loaded else 0.28
            target_v = min(spd, max(0.08, 0.7 * dist))
            target_w = max(-max_w_eff, min(max_w_eff, 1.8 * heading_err))
        self.publish_ramped_cmd(target_v, target_w)
        return False

    def send_plc_request(self, event_type: str, payload: str = '') -> bool:
        if not self.cli_plc.service_is_ready():
            if (time.monotonic() - self.plc_req_start_time) > self.plc_timeout_sec:
                self.state_id = RobotStatus.STATE_FAULT
                self.last_plc_rx = 'PLC servisi yanıt vermiyor'
            return False
        req = PlcCommand.Request()
        req.robot_id = 'TEKNOFEST_FORKLIFT_01'
        req.event_type = event_type
        req.current_node = self.current_node
        req.payload = payload
        self.last_plc_tx = f'{event_type} ({self.current_node})'
        self.plc_req_start_time = time.monotonic()
        self.pending_plc_future = self.cli_plc.call_async(req)
        return True

    # =========================================================================
    # ROTA VE ÇİZGİ TAKİP KONTROLCÜSÜ
    # =========================================================================
    def execute_route_step(self) -> bool:
        if not self.active_route or self.route_index >= len(self.active_route):
            self.stop_robot()
            return True

        target_name = self.active_route[self.route_index]
        tx, ty, node_yaw = self.nodes[target_name]
        tyaw = self.goal_yaw_override if (
            self.route_index == len(self.active_route) - 1 and self.goal_yaw_override is not None
        ) else node_yaw
        sx, sy = self.segment_start_xy

        dx = tx - self.robot_x
        dy = ty - self.robot_y
        dist_to_target = math.hypot(dx, dy)
        self.goal_pos_error_m = float(dist_to_target)

        seg_dx = tx - sx
        seg_dy = ty - sy
        seg_len = math.hypot(seg_dx, seg_dy)
        if seg_len > 1e-3:
            cte = ((self.robot_x - sx) * (-seg_dy) + (self.robot_y - sy) * seg_dx) / seg_len
            along_rem = (dx * seg_dx + dy * seg_dy) / seg_len
            seg_angle = math.atan2(seg_dy, seg_dx)
        else:
            cte = 0.0
            along_rem = dist_to_target
            seg_angle = math.atan2(dy, dx) if dist_to_target > 1e-4 else self.robot_yaw
        self.cross_track_error_m = float(abs(cte))

        prev_name = self.active_route[self.route_index - 1] if self.route_index > 0 else self.current_node
        is_reverse_dock = (prev_name, target_name) in self.reverse_dock_segments

        cmd = Twist()

        reached_xy = (dist_to_target <= self.pos_tol) or (
            dist_to_target <= 0.06 and along_rem <= 0.01
        )
        if reached_xy:
            if self.route_index == len(self.active_route) - 1:
                yaw_err = normalize_angle(tyaw - self.robot_yaw)
                self.goal_yaw_error_deg = float(abs(math.degrees(yaw_err)))
                if abs(yaw_err) > self.yaw_tol_rad:
                    self.publish_ramped_cmd(0.0, max(-0.5, min(0.5, 1.8 * yaw_err)))
                    return False

            self.current_node = target_name
            self.segment_start_xy = (tx, ty)
            self.route_index += 1
            if self.route_index >= len(self.active_route):
                self.stop_robot()
                return True
            return False

        path_angle = seg_angle if (dist_to_target < 0.20 and seg_len > 1e-3) else math.atan2(dy, dx)
        desired_yaw = normalize_angle(path_angle + math.pi) if is_reverse_dock else path_angle
        heading_err = normalize_angle(desired_yaw - self.robot_yaw)
        self.goal_yaw_error_deg = float(abs(math.degrees(heading_err)))

        max_w_eff = 0.52 if self.is_loaded else self.max_w
        slow_scale = 0.48 if (self.obstacle_slow and not is_reverse_dock) else 1.0

        turn_in_place_thresh = 0.65 if dist_to_target < 0.15 else 0.25
        if abs(heading_err) > turn_in_place_thresh:
            target_v = 0.0
            target_w = max(-max_w_eff, min(max_w_eff, 2.0 * heading_err))
            self.publish_ramped_cmd(target_v, target_w)
            return False

        if is_reverse_dock:
            speed = min(self.dock_v, max(0.06, 0.65 * dist_to_target))
            target_v = -speed
            vision_corr = (0.7 * self.line_lat_err + 0.35 * self.line_yaw_err) if self.line_valid else 0.0
            ang = 2.2 * heading_err - 1.4 * cte + vision_corr
        else:
            speed = min(self.max_v * slow_scale, max(0.08, 0.85 * dist_to_target))
            target_v = speed
            ang = 2.0 * heading_err - 1.5 * cte

        target_w = max(-max_w_eff, min(max_w_eff, ang))
        self.publish_ramped_cmd(target_v, target_w)
        return False

    # =========================================================================
    # İLERİ SEVİYE A-B-C-D GÖREV PLANLAYICI YARDIMCISI
    # =========================================================================
    def start_advanced_leg(self, goal_station: str):
        """Hedef istasyona rota kurar; kapıdan geçiyorsa otomatik kapı durağına böler."""
        full_route = self.compute_optimal_route(self.current_node, goal_station)
        if not full_route:
            self.get_logger().error(f'Rota bulunamadı: {self.current_node} -> {goal_station}')
            self.phase = 'ALL_COMPLETED'
            return

        # Kapı geçişi var mı kontrol et (q5->q6 veya q6->q5)
        for i in range(len(full_route) - 1):
            pair = (full_route[i], full_route[i + 1])
            if pair in (('q5', 'q6'), ('q6', 'q5')):
                entry_q, exit_q = pair
                self.door_cross_dir = pair
                self.sub_goal_after_door = goal_station
                door_yaw = 0.0 if entry_q == 'q5' else math.pi
                if self.current_node == entry_q:
                    self.plc_req_start_time = time.monotonic()
                    self.door_open_confirmed = False
                    self.phase = 'ADV_WAIT_DOOR'
                    self.phase_timer = 0.0
                else:
                    self.assign_route(self.current_node, entry_q, final_yaw=door_yaw)
                    self.phase = 'ADV_TO_DOOR'
                return

        self.door_cross_dir = None
        self.sub_goal_after_door = None
        self.assign_route(self.current_node, goal_station)
        self.phase = 'ADV_MOVING'

    def verify_dropoff_rfid(self, station: str, expected_rfid: str):
        seen_rfid = self.station_rfid_seen.get(station, self.last_rfid_tag)
        rfid_ok = (not expected_rfid) or (seen_rfid == expected_rfid) or (self.last_rfid_station == station)
        station_ok = (not self.expected_dropoff_station) or (station == self.expected_dropoff_station)
        pos_ok = (self.goal_pos_error_m <= 0.075)
        verified = rfid_ok and station_ok and pos_ok
        payload = {
            'station': station,
            'expected_station': self.expected_dropoff_station or station,
            'expected_rfid': expected_rfid,
            'seen_rfid': seen_rfid,
            'pos_error_m': round(self.goal_pos_error_m, 4),
            'verified': verified,
            'timestamp': time.strftime('%H:%M:%S'),
        }
        self.pub_dropoff_chk.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        if verified:
            self.get_logger().info(
                f'Bırakma doğrulandı ({station}, RFID: {seen_rfid or expected_rfid}, '
                f'hata: {self.goal_pos_error_m*100:.1f} cm).'
            )
        else:
            self.get_logger().error(
                f'Bırakma uyuşmazlığı tespit edildi! Hedef: {self.expected_dropoff_station}, '
                f'mevcut: {station}, RFID: {seen_rfid} (beklenen: {expected_rfid}).'
            )

    # =========================================================================
    # ANA DURUM MAKİNESİ DÖNGÜSÜ (20 Hz)
    # =========================================================================
    def control_loop(self):
        self.publish_status()

        self.elec_tick += 1
        if self.elec_tick >= 4:
            self.elec_tick = 0
            self.publish_electrical_telemetry()

        if self.emergency_stop_active:
            self.state_id = RobotStatus.STATE_EMERGENCY_STOP
            self.plc_req_start_time = time.monotonic()
            self.stop_robot()
            self.update_fork_effort_control(hold_pos=self.estop_fork_hold_pos)
            return

        self.update_fork_effort_control()

        if self.manual_switch_active:
            return

        # 15 sn engel kuralı, periyodik ikaz sesi, kamera bildirimi ve dolaşma
        if self.bypass_active:
            self.execute_bypass_step()
            return

        moving_phases = (
            'ADV_MOVING', 'ADV_TO_DOOR', 'ADV_PASS_DOOR',
            'GO_TO_PICKUP', 'GO_TO_DOOR_OUT', 'PASS_DOOR_OUT',
            'GO_TO_DROPOFF', 'GO_TO_DOOR_RET', 'PASS_DOOR_RET',
            'GO_TO_START', 'GO_TO_CHARGER',
        )
        if self.obstacle_detected and self.phase in moving_phases and time.monotonic() > self.bypass_cooldown_until:
            self.plc_req_start_time = time.monotonic()
            self.stop_robot()
            self.obstacle_wait_sec += self.control_dt

            if (self.obstacle_wait_sec - self.last_beep_wait_sec) >= self.beep_interval_sec or not self.warning_sound_active:
                self.last_beep_wait_sec = self.obstacle_wait_sec
                self.publish_warning_sound(True)

            if not self.snapshot_sent_for_stop and self.obstacle_wait_sec >= self.snapshot_delay_sec:
                self.snapshot_sent_for_stop = True
                self.publish_obstacle_camera_alert()

            if self.obstacle_wait_sec >= self.bypass_wait_limit:
                self.start_obstacle_bypass()
            return
        elif self.obstacle_wait_sec > 0.0 or self.warning_sound_active:
            if self.obstacle_wait_sec > 0.2:
                self.get_logger().info(
                    f'Engel {self.obstacle_wait_sec:.1f} sn içinde kalktı, rotaya yumuşak devam ediliyor.'
                )
            self.obstacle_wait_sec = 0.0
            self.last_beep_wait_sec = -10.0
            self.snapshot_sent_for_stop = False
            self.publish_warning_sound(False)
            self.rejoin_active_route_forward(allow_skip=False)

        if self.phase not in ('IDLE', 'CHARGING', 'COMPLETED', 'ALL_COMPLETED', 'WAIT_NEXT_MISSION'):
            self.battery_pct = max(5.0, self.battery_pct - self.battery_drain * self.control_dt)

        # Kritik batarya otomatik şarj koruması
        if (self.battery_pct < self.low_batt_thresh and
                not self.going_to_charger and
                not self.is_loaded and
                not self.is_in_right_zone() and
                self.phase not in (
                    'IDLE', 'ALL_COMPLETED', 'GO_TO_CHARGER', 'CHARGING',
                    'WAIT_DOOR_RET', 'PASS_DOOR_RET', 'ADV_WAIT_DOOR', 'ADV_PASS_DOOR'
                )):
            self.get_logger().warn(f'Batarya düşük (%{self.battery_pct:.1f}), şarj alanına gidiliyor.')
            self.going_to_charger = True
            self.assign_route(self.current_node, 'CHARGER')
            self.phase = 'GO_TO_CHARGER'
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            return

        # ---------------------------------------------------------------------
        # BAŞLANGIÇ FAZI
        # ---------------------------------------------------------------------
        if self.phase == 'IDLE':
            self.state_id = RobotStatus.STATE_IDLE
            self.command_fork_height(0.0)
            if self.auto_start and self.odom_received:
                self.start_delay_counter += 1
                if self.start_delay_counter >= 40:
                    self.mission_start_time = time.monotonic()
                    self.plc_req_start_time = time.monotonic()
                    self.load_delivered_flag = False
                    if self.mission_mode == 'advanced_abcd':
                        self.step_index = 0
                        self.plc_connected = self.cli_plc.service_is_ready()
                        self.phase = 'ADV_NEXT_STEP'
                        self.state_id = RobotStatus.STATE_TASK_PROCESSING
                    else:
                        self.phase = 'REQUEST_PLC_TASK'
                        self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND

        # ---------------------------------------------------------------------
        # İLERİ SEVİYE A-B-C-D SIRALANABİLİR GÖREV AKIŞI
        # ---------------------------------------------------------------------
        elif self.phase == 'ADV_NEXT_STEP':
            if self.step_index >= len(self.mission_steps):
                self.stop_robot()
                self.command_fork_height(0.0)
                self.active_route = []
                self.pickup_target = ''
                self.dropoff_target = ''
                self.last_plc_rx = f'Tüm A-B-C-D görev adımları tamamlandı ({len(self.mission_steps)}/{len(self.mission_steps)}).'
                self.phase = 'ALL_COMPLETED'
                self.state_id = RobotStatus.STATE_IDLE
                self.get_logger().info('Tüm ileri seviye A-B-C-D görev akışı başarıyla tamamlandı.')
                return

            self.active_step = self.mission_steps[self.step_index]
            st_name = str(self.active_step.get('station', 'START'))
            action = str(self.active_step.get('action', 'visit'))
            label = str(self.active_step.get('label', f'{action}:{st_name}'))

            if action == 'pickup':
                self.pickup_target = st_name
                self.dropoff_target = str(self.active_step.get('expected_dropoff', ''))
                self.expected_dropoff_station = self.dropoff_target
                self.mission_start_time = time.monotonic()
            elif action == 'dropoff':
                self.dropoff_target = st_name
            else:
                if not self.is_loaded:
                    self.pickup_target = st_name
                    self.dropoff_target = ''

            self.last_plc_rx = label
            self.get_logger().info(f'Adım {self.step_index + 1}/{len(self.mission_steps)}: {label}')
            self.start_advanced_leg(st_name)

        elif self.phase == 'ADV_TO_DOOR':
            self.state_id = RobotStatus.STATE_MOVING_LOADED if self.is_loaded else RobotStatus.STATE_MOVING_UNLOADED
            if self.execute_route_step():
                self.stop_robot()
                self.plc_req_start_time = time.monotonic()
                self.door_open_confirmed = False
                self.phase = 'ADV_WAIT_DOOR'
                self.phase_timer = 0.0

        elif self.phase == 'ADV_WAIT_DOOR':
            self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND
            self.stop_robot()
            entry_q, exit_q = self.door_cross_dir
            evt_name = 'AT_DOOR_Q5' if entry_q == 'q5' else 'AT_DOOR_Q6'
            if not self.door_open_confirmed:
                if self.pending_plc_future is None:
                    self.send_plc_request(evt_name)
                elif self.pending_plc_future.done():
                    res = self.pending_plc_future.result()
                    self.pending_plc_future = None
                    if res and res.door_open:
                        self.plc_connected = True
                        self.last_plc_rx = res.message
                        self.door_open_confirmed = True
                        self.phase_timer = 0.0
                elif (time.monotonic() - self.plc_req_start_time) > self.plc_timeout_sec:
                    self.pending_plc_future = None
                    self.state_id = RobotStatus.STATE_FAULT
            else:
                self.phase_timer += self.control_dt
                if self.phase_timer >= 2.0:
                    self.door_open_confirmed = False
                    pass_yaw = 0.0 if entry_q == 'q5' else math.pi
                    self.assign_route(entry_q, exit_q, final_yaw=pass_yaw)
                    self.phase = 'ADV_PASS_DOOR'

        elif self.phase == 'ADV_PASS_DOOR':
            self.state_id = RobotStatus.STATE_MOVING_LOADED if self.is_loaded else RobotStatus.STATE_MOVING_UNLOADED
            if self.execute_route_step():
                self.send_plc_request('DOOR_PASSED')
                self.pending_plc_future = None
                next_goal = self.sub_goal_after_door
                self.door_cross_dir = None
                self.sub_goal_after_door = None
                self.assign_route(self.current_node, next_goal)
                self.phase = 'ADV_MOVING'

        elif self.phase == 'ADV_MOVING':
            if self.active_step and self.active_step.get('station') == 'START' and not self.is_loaded:
                self.state_id = RobotStatus.STATE_RETURNING_HOME
            else:
                self.state_id = RobotStatus.STATE_MOVING_LOADED if self.is_loaded else RobotStatus.STATE_MOVING_UNLOADED

            if self.execute_route_step():
                self.stop_robot()
                action = str(self.active_step.get('action', 'visit'))
                st_name = str(self.active_step.get('station', self.current_node))
                if action == 'pickup':
                    self.phase = 'ADV_PICKING_UP'
                    self.phase_timer = 0.0
                    self.command_fork_height(0.15)
                    self.get_logger().info(
                        f'{st_name} istasyonunda yük kaldırılıyor '
                        f'(konum hatası: {self.goal_pos_error_m*100:.1f} cm, yön: {self.goal_yaw_error_deg:.1f}°).'
                    )
                elif action == 'dropoff':
                    exp_rfid = str(self.active_step.get('expected_rfid', ''))
                    self.verify_dropoff_rfid(st_name, exp_rfid)
                    self.phase = 'ADV_DROPPING_OFF'
                    self.phase_timer = 0.0
                    self.command_fork_height(0.0)
                    self.get_logger().info(
                        f'{st_name} istasyonuna yük indiriliyor '
                        f'(konum hatası: {self.goal_pos_error_m*100:.1f} cm, yön: {self.goal_yaw_error_deg:.1f}°).'
                    )
                else:
                    self.get_logger().info(f'{st_name} istasyonu ziyareti tamamlandı.')
                    self.step_index += 1
                    self.phase = 'ADV_NEXT_STEP'

        elif self.phase == 'ADV_PICKING_UP':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.command_fork_height(0.15)
            self.phase_timer += self.control_dt
            if (self.fork_pos >= 0.135 and self.phase_timer >= 1.5) or self.phase_timer >= 6.0:
                self.is_loaded = True
                self.carried_rfid_tag = self.last_rfid_tag
                self.get_logger().info(
                    f'Yük kaldırıldı (çatal: {self.fork_pos*100:.1f} cm, hedef: {self.expected_dropoff_station}).'
                )
                self.step_index += 1
                self.phase = 'ADV_NEXT_STEP'

        elif self.phase == 'ADV_DROPPING_OFF':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.command_fork_height(0.0)
            self.phase_timer += self.control_dt
            if (self.fork_pos <= 0.015 and self.phase_timer >= 1.5) or self.phase_timer >= 6.0:
                self.is_loaded = False
                self.load_delivered_flag = True
                self.completed_missions += 1
                self.expected_dropoff_station = ''
                self.carried_rfid_tag = ''
                self.send_plc_request('LOAD_DELIVERED')
                self.pending_plc_future = None
                self.get_logger().info(
                    f'Yük indirildi (çatal: {self.fork_pos*100:.1f} cm, tamamlanan teslimat: {self.completed_missions}).'
                )
                self.step_index += 1
                self.phase = 'ADV_NEXT_STEP'

        # ---------------------------------------------------------------------
        # KLASİK PLC MODU (legacy_plc) — GERİYE DÖNÜK UYUMLULUK
        # ---------------------------------------------------------------------
        elif self.phase == 'REQUEST_PLC_TASK':
            self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND
            if self.pending_plc_future is None:
                self.send_plc_request('CONNECT_AND_REQUEST_TASK')
            elif self.pending_plc_future.done():
                res = self.pending_plc_future.result()
                self.pending_plc_future = None
                if res and res.accepted:
                    self.plc_connected = True
                    self.last_plc_rx = res.message
                    self.pickup_target = res.pickup_target
                    self.dropoff_target = res.dropoff_target
                    self.state_id = RobotStatus.STATE_TASK_PROCESSING
                    self.assign_route(self.current_node, self.pickup_target)
                    self.phase = 'GO_TO_PICKUP'
                elif res and res.command == 'ALL_MISSIONS_COMPLETED':
                    self.plc_connected = True
                    self.last_plc_rx = res.message
                    self.pickup_target = ''
                    self.dropoff_target = ''
                    self.active_route = []
                    self.phase = 'ALL_COMPLETED'
                    self.state_id = RobotStatus.STATE_IDLE
                else:
                    self.state_id = RobotStatus.STATE_FAULT
            elif (time.monotonic() - self.plc_req_start_time) > self.plc_timeout_sec:
                self.pending_plc_future = None
                self.state_id = RobotStatus.STATE_FAULT

        elif self.phase == 'GO_TO_PICKUP':
            self.state_id = RobotStatus.STATE_MOVING_UNLOADED
            if self.execute_route_step():
                self.phase = 'PICKING_UP'
                self.phase_timer = 0.0
                self.command_fork_height(0.15)

        elif self.phase == 'PICKING_UP':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.command_fork_height(0.15)
            self.phase_timer += self.control_dt
            if (self.fork_pos >= 0.135 and self.phase_timer >= 1.5) or self.phase_timer >= 6.0:
                self.is_loaded = True
                self.assign_route(self.current_node, 'q5', final_yaw=0.0)
                self.phase = 'GO_TO_DOOR_OUT'

        elif self.phase == 'GO_TO_DOOR_OUT':
            self.state_id = RobotStatus.STATE_MOVING_LOADED
            if self.execute_route_step():
                self.stop_robot()
                self.plc_req_start_time = time.monotonic()
                self.door_open_confirmed = False
                self.phase = 'WAIT_DOOR_OUT'
                self.phase_timer = 0.0

        elif self.phase == 'WAIT_DOOR_OUT':
            self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND
            self.stop_robot()
            if not self.door_open_confirmed:
                if self.pending_plc_future is None:
                    self.send_plc_request('AT_DOOR_Q5')
                elif self.pending_plc_future.done():
                    res = self.pending_plc_future.result()
                    self.pending_plc_future = None
                    if res and res.door_open:
                        self.last_plc_rx = res.message
                        self.door_open_confirmed = True
                        self.phase_timer = 0.0
            else:
                self.phase_timer += self.control_dt
                if self.phase_timer >= 2.0:
                    self.door_open_confirmed = False
                    self.assign_route('q5', 'q6', final_yaw=0.0)
                    self.phase = 'PASS_DOOR_OUT'

        elif self.phase == 'PASS_DOOR_OUT':
            self.state_id = RobotStatus.STATE_MOVING_LOADED
            if self.execute_route_step():
                self.send_plc_request('DOOR_PASSED')
                self.pending_plc_future = None
                self.assign_route('q6', self.dropoff_target)
                self.phase = 'GO_TO_DROPOFF'

        elif self.phase == 'GO_TO_DROPOFF':
            self.state_id = RobotStatus.STATE_MOVING_LOADED
            if self.execute_route_step():
                self.stop_robot()
                self.command_fork_height(0.0)
                self.phase = 'DROPPING_OFF'
                self.phase_timer = 0.0

        elif self.phase == 'DROPPING_OFF':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.command_fork_height(0.0)
            self.phase_timer += self.control_dt
            if (self.fork_pos <= 0.015 and self.phase_timer >= 1.5) or self.phase_timer >= 6.0:
                self.is_loaded = False
                self.load_delivered_flag = True
                self.send_plc_request('LOAD_DELIVERED')
                self.pending_plc_future = None
                self.assign_route(self.current_node, 'q6', final_yaw=math.pi)
                self.phase = 'GO_TO_DOOR_RET'

        elif self.phase == 'GO_TO_DOOR_RET':
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            if self.execute_route_step():
                self.stop_robot()
                self.plc_req_start_time = time.monotonic()
                self.door_open_confirmed = False
                self.phase = 'WAIT_DOOR_RET'
                self.phase_timer = 0.0

        elif self.phase == 'WAIT_DOOR_RET':
            self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND
            self.stop_robot()
            if not self.door_open_confirmed:
                if self.pending_plc_future is None:
                    self.send_plc_request('AT_DOOR_Q6')
                elif self.pending_plc_future.done():
                    res = self.pending_plc_future.result()
                    self.pending_plc_future = None
                    if res and res.door_open:
                        self.last_plc_rx = res.message
                        self.door_open_confirmed = True
                        self.phase_timer = 0.0
            else:
                self.phase_timer += self.control_dt
                if self.phase_timer >= 2.0:
                    self.door_open_confirmed = False
                    self.assign_route('q6', 'q5', final_yaw=math.pi)
                    self.phase = 'PASS_DOOR_RET'

        elif self.phase == 'PASS_DOOR_RET':
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            if self.execute_route_step():
                self.send_plc_request('DOOR_PASSED')
                self.pending_plc_future = None
                self.assign_route('q5', 'START')
                self.phase = 'GO_TO_START'

        elif self.phase == 'GO_TO_START':
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            if self.execute_route_step():
                self.stop_robot()
                self.command_fork_height(0.0)
                self.completed_missions += 1
                self.send_plc_request('AT_WAITING_AREA')
                self.pending_plc_future = None
                self.phase = 'WAIT_NEXT_MISSION' if self.auto_chain_missions else 'COMPLETED'
                self.phase_timer = 0.0
                self.state_id = RobotStatus.STATE_IDLE

        elif self.phase == 'WAIT_NEXT_MISSION':
            self.state_id = RobotStatus.STATE_IDLE
            self.stop_robot()
            self.phase_timer += self.control_dt
            if self.phase_timer >= self.next_mission_delay_sec:
                self.mission_start_time = time.monotonic()
                self.plc_req_start_time = time.monotonic()
                self.pending_plc_future = None
                self.phase = 'REQUEST_PLC_TASK'

        elif self.phase == 'GO_TO_CHARGER':
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            if self.execute_route_step():
                self.stop_robot()
                self.phase = 'CHARGING'
                self.phase_timer = 0.0
                self.get_logger().info('Şarj istasyonuna yanaşıldı, batarya doluyor.')

        elif self.phase == 'CHARGING':
            self.state_id = RobotStatus.STATE_IDLE
            self.stop_robot()
            self.battery_pct = min(100.0, self.battery_pct + 15.0 * self.control_dt)
            if self.battery_pct >= 99.5:
                self.battery_pct = 100.0
                self.going_to_charger = False
                self.get_logger().info('Şarj tamamlandı (%100), göreve devam ediliyor.')
                if self.mission_mode == 'advanced_abcd':
                    self.phase = 'ADV_NEXT_STEP'
                else:
                    self.assign_route('CHARGER', 'START')
                    self.phase = 'GO_TO_START'

        elif self.phase in ('COMPLETED', 'ALL_COMPLETED'):
            self.state_id = RobotStatus.STATE_IDLE
            self.stop_robot()

    def publish_status(self):
        msg = RobotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.state_id = self.state_id
        msg.state_name = self.STATE_LABELS.get(self.state_id, 'Bilinmiyor')
        msg.manual_switch_active = self.manual_switch_active
        msg.emergency_stop_active = self.emergency_stop_active
        msg.obstacle_detected = self.obstacle_detected
        msg.is_loaded = self.is_loaded
        msg.battery_percentage = float(self.battery_pct)
        msg.current_pickup_target = self.pickup_target if self.pickup_target else '-'
        msg.current_dropoff_target = self.dropoff_target if self.dropoff_target else '-'
        msg.current_node = self.current_node
        msg.active_route = list(self.active_route)
        msg.cross_track_error_m = float(self.cross_track_error_m)
        msg.goal_position_error_m = float(self.goal_pos_error_m)
        msg.goal_heading_error_deg = float(self.goal_yaw_error_deg)
        msg.last_qr_id = self.last_qr_id
        msg.last_qr_pose_in_camera = self.last_qr_pose
        msg.plc_connected = self.plc_connected
        msg.last_plc_tx = self.last_plc_tx
        msg.last_plc_rx = self.last_plc_rx
        msg.elapsed_time_sec = float(time.monotonic() - self.mission_start_time)
        self.pub_status.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HybridMissionNode()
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


def should_bypass_obstacle(path_blocked: bool, obstacle_behind_goal: bool = False) -> bool:
    # Hedef rotasi kapanmiyorsa veya engel hedefin gerisindeyse gereksiz dolasma acilmaz.
    if obstacle_behind_goal:
        return False
    return bool(path_blocked)

def compute_wide_side_bypass(obs_x: float, obs_y: float, robot_width: float = 0.75, fork_margin: float = 0.25, safety_margin: float = 0.45):
    # Engelin hemen arkasina gecmeden yan koridordan genis emniyet payi ile sapma noktasi uretir.
    offset = (robot_width * 0.5) + fork_margin + safety_margin
    return (obs_x, obs_y + offset), (obs_x, obs_y - offset)

def should_record_task_video(phase: str) -> bool:
    # Yalnizca yanasma, alma ve birakma asamasinda kayit acik; bosta/seyirde kapali.
    return phase.lower() in {"approach", "approach_pick", "pick", "approach_drop", "drop"}

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
Otonom Forklift Hibrit Navigasyon, Dijkstra Rota Optimizasyonu ve 8-Durumlu Görev Makinesi

Denetim & Düzeltmeler:
1. TF Çakışma Koruması: slam_toolbox aktifken (/map yayıncısı varken) map->odom TF yayını
   otomatik devre dışı bırakılır; slam_toolbox map_start_pose ile aynı koordinat sistemini paylaşır.
2. Palet Çatal Geometrisi: A1/A2/A3 duruş koordinatları y=2.50 m (q2..q4'ten tam 1.50 m ileride)
   olarak düzeltilmiş ve çatal merkezinin (y=3.25 m) palet merkezine çarpmadan tam oturması sağlanmıştır.
3. Sağ Bölge (%20 Altı Otomatik Şarj) Kapı Koruması: Robot sağ bölgede (B1..B3/D4..D6/q6) iken
   batarya %20 altına düşerse kapalı PLC kapısına çarpmadan önce zorunlu q6->PLC Kapı İzin->q5
   geçişini tamamlar, ardından q5'ten CHARGER'a yönelir.
4. Şarj Sonrası Görev Kurtarma: Robot henüz yükü almadan (GO_TO_PICKUP) şarja gittiyse %100 şarj
   sonrası yarım kalan alma görevine (GO_TO_PICKUP) geri döner; yükü teslim ettikten sonra şarja
   gittiyse şarj sonrası START bekleme noktasına geçip PLC'ye AT_WAITING_AREA bildirir.
5. PLC Haberleşme Zaman Aşımı (Timeout -> STATE_FAULT): PLC servisi 5.0 sn yanıt vermezse
   g) Hata durumu (STATE_FAULT) aktifleşir ve bağlantı geldiğinde kurtarılır.
"""

import heapq
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float64MultiArray
from geometry_msgs.msg import Twist, Vector3, Pose, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from forklift_interfaces.msg import RobotStatus, QrDetection
from forklift_interfaces.srv import PlcCommand, SetRoute


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class HybridMissionNode(Node):
    # Şartname Madde 3.1.1-10'daki 8 Zorunlu Durum Tanımı
    STATE_LABELS = {
        RobotStatus.STATE_IDLE: 'a) Göreve hazır bekleme durumu (idle)',
        RobotStatus.STATE_TASK_PROCESSING: 'b) Görev alındı işleniyor durumu',
        RobotStatus.STATE_MOVING_UNLOADED: 'c) Görev alındı yüksüz hareket durumu',
        RobotStatus.STATE_MOVING_LOADED: 'd) Görev alındı yüklü hareket durumu',
        RobotStatus.STATE_WAITING_PLC_COMMAND: 'e) Fabrika otomasyon sistemi komut bekleniyor durumu',
        RobotStatus.STATE_RETURNING_HOME: 'f) Görev tamamlandı, başlangıç noktasına hareket durumu',
        RobotStatus.STATE_FAULT: 'g) Hata durumu (forklift otonom mobil robotta hata var)',
        RobotStatus.STATE_EMERGENCY_STOP: 'h) Acil stop durumu',
    }

    RIGHT_ZONE_NODES = {'q6', 'D4', 'D5', 'q9', 'B1', 'q8', 'B2', 'D6', 'q7', 'B3'}

    def __init__(self):
        super().__init__('hybrid_mission_node')

        # Parametreler
        self.declare_parameter('spawn_x', -5.2)
        self.declare_parameter('spawn_y', -3.0)
        self.declare_parameter('spawn_yaw', 1.57079632679)
        self.declare_parameter('publish_map_odom_tf', True)
        self.declare_parameter('auto_start_mission', True)
        self.declare_parameter('auto_chain_missions', True)
        self.declare_parameter('next_mission_delay_sec', 2.0)
        self.declare_parameter('max_linear_speed', 0.42)
        self.declare_parameter('docking_speed', 0.16)
        self.declare_parameter('max_angular_speed', 0.85)
        self.declare_parameter('position_tolerance_m', 0.04)     # < 0.075 m (+/- 7.5 cm şartname sınırı)
        self.declare_parameter('heading_tolerance_deg', 2.5)     # < 5.0 derece (+/- 5 deg şartname sınırı)
        self.declare_parameter('battery_drain_per_sec', 0.08)
        self.declare_parameter('low_battery_threshold', 20.0)
        self.declare_parameter('plc_timeout_sec', 5.0)

        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        self.publish_map_odom_tf = bool(self.get_parameter('publish_map_odom_tf').value)
        self.auto_start = bool(self.get_parameter('auto_start_mission').value)
        self.auto_chain_missions = bool(self.get_parameter('auto_chain_missions').value)
        self.next_mission_delay_sec = float(self.get_parameter('next_mission_delay_sec').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.dock_v = float(self.get_parameter('docking_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.pos_tol = float(self.get_parameter('position_tolerance_m').value)
        self.yaw_tol_rad = math.radians(float(self.get_parameter('heading_tolerance_deg').value))
        self.battery_drain = float(self.get_parameter('battery_drain_per_sec').value)
        self.low_batt_thresh = float(self.get_parameter('low_battery_threshold').value)
        self.plc_timeout_sec = float(self.get_parameter('plc_timeout_sec').value)

        # =====================================================================
        # ŞEKİL-1 FABRİKA TOPOLOJİK DÜĞÜM HARİTASI VE KOMŞULUK GRAFI
        # q2/q3/q4 (y=1.00) -> A1/A2/A3 (y=2.50): Tam 1.50 m renkli şerit!
        # q9/q8/q7 (x=3.70) -> B1/B2/B3 (x=5.20): Tam 1.50 m renkli şerit!
        # =====================================================================
        self.nodes = {
            'START':   (-5.20, -3.00,  1.570796),
            'CHARGER': (-6.05, -3.00,  1.570796),
            'q1':      (-5.20, -2.00,  1.570796),
            'D1':      (-5.20, -1.00,  0.000000),
            'D2':      (-3.60, -1.00,  0.000000),
            'D3':      (-2.00, -1.00,  0.000000),
            'q2':      (-5.20,  1.00, -1.570796),  # A1'in 1.50m öncesi (çatal -X yönü A1'e bakar)
            'A1':      (-5.20,  2.50, -1.570796),  # Palet A1 alma konumu (çatal merkezi y=3.25m)
            'q3':      (-3.60,  1.00, -1.570796),  # A2'nin 1.50m öncesi
            'A2':      (-3.60,  2.50, -1.570796),  # Palet A2 alma konumu (çatal merkezi y=3.25m)
            'q4':      (-2.00,  1.00, -1.570796),  # A3'ün 1.50m öncesi
            'A3':      (-2.00,  2.50, -1.570796),  # Palet A3 alma konumu (çatal merkezi y=3.25m)
            'q5':      (-1.30, -1.00,  0.000000),  # Kontrollü kapı sol giriş QR noktası
            'q6':      ( 1.30, -1.00,  0.000000),  # Kontrollü kapı sağ çıkış QR noktası
            'D4':      ( 2.20, -1.00,  0.000000),
            'D5':      ( 2.20,  2.20,  0.000000),
            'q9':      ( 3.70,  2.20,  3.141593),  # B1'in 1.50m öncesi (çatal -X yönü B1'e bakar)
            'B1':      ( 5.20,  2.20,  3.141593),  # B1 bırakma noktası (çatal merkezi x=5.95m)
            'q8':      ( 3.70, -1.00,  3.141593),  # B2'nin 1.50m öncesi
            'B2':      ( 5.20, -1.00,  3.141593),  # B2 bırakma noktası (çatal merkezi x=5.95m)
            'D6':      ( 2.20, -3.20,  0.000000),
            'q7':      ( 3.70, -3.20,  3.141593),  # B3'ün 1.50m öncesi
            'B3':      ( 5.20, -3.20,  3.141593),  # B3 bırakma noktası (çatal merkezi x=5.95m)
        }

        self.edges = {
            'START':   ['q1', 'CHARGER'],
            'CHARGER': ['START'],
            'q1':      ['START', 'D1'],
            'D1':      ['q1', 'q2', 'D2'],
            'q2':      ['D1', 'A1'],
            'A1':      ['q2'],
            'D2':      ['D1', 'q3', 'D3'],
            'q3':      ['D2', 'A2'],
            'A2':      ['q3'],
            'D3':      ['D2', 'q4', 'q5'],
            'q4':      ['D3', 'A3'],
            'A3':      ['q4'],
            'q5':      ['D3', 'q6'],
            'q6':      ['q5', 'D4'],
            'D4':      ['q6', 'D5', 'q8', 'D6'],
            'D5':      ['D4', 'q9'],
            'q9':      ['D5', 'B1'],
            'B1':      ['q9'],
            'q8':      ['D4', 'B2'],
            'B2':      ['q8'],
            'D6':      ['D4', 'q7'],
            'q7':      ['D6', 'B3'],
            'B3':      ['q7'],
        }

        # 1.5m Çizgi Takibi + Çatal (-X) Yönünde Geri Yanaşma Yapılan Hassas Kollar
        self.reverse_dock_segments = {
            ('q2', 'A1'), ('q3', 'A2'), ('q4', 'A3'),
            ('q9', 'B1'), ('q8', 'B2'), ('q7', 'B3'),
        }

        # Durum Değişkenleri
        self.state_id = RobotStatus.STATE_IDLE
        self.prev_state_before_stop = RobotStatus.STATE_IDLE
        self.manual_switch_active = False
        self.emergency_stop_active = False
        self.obstacle_detected = False
        self.is_loaded = False
        self.battery_pct = 100.0
        self.going_to_charger = False
        self.load_delivered_flag = False

        self.pickup_target = ''
        self.dropoff_target = ''
        self.current_node = 'START'
        self.active_route = []
        self.route_index = 0
        self.segment_start_xy = (self.spawn_x, self.spawn_y)
        self.goal_yaw_override = None

        self.phase = 'IDLE'
        self.phase_timer = 0.0
        self.door_open_confirmed = False
        self.completed_missions = 0
        self.mission_start_time = time.monotonic()

        self.odom_received = False
        self.loc_odom_received = False
        self.wheel_ox = 0.0
        self.wheel_oy = 0.0
        self.wheel_oyaw = 0.0
        self.fork_pos = 0.0
        self.fork_vel = 0.0
        self.fork_cmd_pos = 0.0
        self.fork_err_int = 0.0
        self.target_fork_height = 0.0
        self.estop_fork_hold_pos = 0.0
        self.fork_pub_counter = 0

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

        self.plc_connected = False
        self.last_plc_tx = 'Bekleniyor...'
        self.last_plc_rx = 'Bekleniyor...'
        self.pending_plc_future = None
        self.plc_req_start_time = 0.0

        self.tf_broadcaster = TransformBroadcaster(self)
        self.pub_cmd_vel = self.create_publisher(
            Twist, '/diff_drive_controller/cmd_vel_unstamped', 10)
        self.pub_fork = self.create_publisher(
            Float64MultiArray, '/fork_lift_controller/commands', 10)
        self.pub_status = self.create_publisher(
            RobotStatus, '/robot/status', 10)
        self.pub_path = self.create_publisher(
            Path, '/mission/active_path', 5)

        self.sub_loc_odom = self.create_subscription(
            Odometry, '/localization/odom', self.loc_odom_cb, 20)
        self.sub_odom = self.create_subscription(
            Odometry, '/diff_drive_controller/odom', self.odom_cb, 20)
        self.sub_joint_states = self.create_subscription(
            JointState, '/joint_states', self.joint_state_cb, 20)
        self.sub_qr = self.create_subscription(
            QrDetection, '/perception/qr_detection', self.qr_cb, 10)
        self.sub_line = self.create_subscription(
            Vector3, '/perception/line_error', self.line_cb, 10)
        self.sub_obstacle = self.create_subscription(
            Bool, '/safety/obstacle_stop', self.obstacle_cb, 10)

        self.sub_mode_switch = self.create_subscription(
            Bool, '/hardware/mode_switch', self.mode_switch_cb, 10)
        self.sub_estop = self.create_subscription(
            Bool, '/hardware/emergency_stop', self.estop_cb, 10)
        self.sub_manual_vel = self.create_subscription(
            Twist, '/gui/manual_cmd_vel', self.manual_vel_cb, 10)
        self.sub_start_cmd = self.create_subscription(
            Bool, '/gui/start_mission', self.start_cmd_cb, 10)
        self.sub_sim_battery = self.create_subscription(
            Float32, '/gui/set_battery', self.set_battery_cb, 10)
        self.sub_gui_fork = self.create_subscription(
            Float32, '/gui/fork_target_height', self.gui_fork_cb, 10)

        self.cli_plc = self.create_client(PlcCommand, '/plc/command')
        self.srv_route = self.create_service(SetRoute, '/mission/set_route', self.set_route_cb)

        self.control_dt = 0.05
        self.timer_control = self.create_timer(self.control_dt, self.control_loop)
        self.start_delay_counter = 0

        self.get_logger().info('Hibrit Navigasyon ve 8-Durumlu Görev Makinesi (Düzeltilmiş v2.0) Başlatıldı.')

    # =========================================================================
    # DIJKSTRA EN KISA ROTA OPTİMİZASYONU (Senaryo Adım 7 & Madde 3.1.1-2)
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
        self.get_logger().info(f'[ROTA OPTİMİZASYONU] {start_node} -> {goal_node}: {" -> ".join(route)}')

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
        if self.current_node in self.RIGHT_ZONE_NODES or self.robot_x > 0.0:
            return True
        return False

    # =========================================================================
    # ABONELİK GERİ ÇAĞIRMALARI (CALLBACKS)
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

        if not self.loc_odom_received:
            c = math.cos(self.spawn_yaw)
            s = math.sin(self.spawn_yaw)
            self.robot_x = self.spawn_x + ox * c - oy * s
            self.robot_y = self.spawn_y + ox * s + oy * c
            self.robot_yaw = normalize_angle(self.spawn_yaw + oyaw)

        # slam_toolbox aktif değilken map -> odom TF yayınla (live_map_builder_node /map yayınlarken TF sürer)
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
                f'[QR OKUNDU] ID: {msg.qr_id} | Kamera 3B Konum: '
                f'X={p.x:.3f} m, Y={p.y:.3f} m, Z={p.z:.3f} m, Yaw={math.degrees(msg.yaw_error_rad):.1f} deg'
            )
        self.last_qr_id = msg.qr_id
        self.last_qr_pose = msg.pose_in_camera

    def line_cb(self, msg: Vector3):
        self.line_lat_err = msg.x
        self.line_yaw_err = msg.y
        self.line_valid = (msg.z > 0.5)

    def obstacle_cb(self, msg: Bool):
        self.obstacle_detected = msg.data

    def mode_switch_cb(self, msg: Bool):
        self.manual_switch_active = msg.data
        mode_str = 'MANUEL (Uzaktan Kontrol Aktif)' if self.manual_switch_active else 'OTOMATİK (Uzaktan Kontrol Kilitli)'
        self.get_logger().info(f'[DONANIM ANAHTARI] Robot üzerindeki anahtar konumu: {mode_str}')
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
                f'[ACİL STOP] Acil durdurma butonuna basıldı! Tekerlekler durduruldu, '
                f'çatal hidrolik freni {self.estop_fork_hold_pos*100:.1f} cm seviyesinde kilitlendi.'
            )
        elif not msg.data and self.emergency_stop_active:
            self.emergency_stop_active = False
            self.fork_cmd_pos = max(0.0, min(0.18, self.fork_pos))
            self.plc_req_start_time = time.monotonic()
            self.state_id = self.prev_state_before_stop
            self.get_logger().info('[ACİL STOP KALDIRILDI] Sistem güvenli duruma döndü.')

    def manual_vel_cb(self, msg: Twist):
        if self.emergency_stop_active:
            self.stop_robot()
            return
        if not self.manual_switch_active:
            self.get_logger().warn(
                '[KİLİTLİ] Robot üzerindeki anahtar OTOMATİK konumda! Uzaktan manuel kontrol engellendi.'
            )
            return
        self.pub_cmd_vel.publish(msg)

    def start_cmd_cb(self, msg: Bool):
        if (msg.data and self.odom_received and not self.emergency_stop_active and
                self.phase in ('IDLE', 'COMPLETED', 'ALL_COMPLETED', 'WAIT_NEXT_MISSION')):
            self.mission_start_time = time.monotonic()
            self.plc_req_start_time = time.monotonic()
            self.load_delivered_flag = False
            self.pending_plc_future = None
            self.phase = 'REQUEST_PLC_TASK'
            self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND

    def set_battery_cb(self, msg: Float32):
        self.battery_pct = max(0.0, min(100.0, float(msg.data)))
        self.get_logger().info(f'[BATARYA] Şarj seviyesi güncellendi: %{self.battery_pct:.1f}')

    def gui_fork_cb(self, msg: Float32):
        if self.manual_switch_active and not self.emergency_stop_active:
            self.command_fork_height(max(0.0, min(0.18, float(msg.data))))

    def set_route_cb(self, request: SetRoute.Request, response: SetRoute.Response):
        wps = list(request.waypoint_ids)
        for wp in wps:
            if wp not in self.nodes:
                response.success = False
                response.message = f'Geçersiz düğüm adı: {wp}'
                response.total_distance_m = 0.0
                return response

        full_route = []
        total_dist = 0.0
        for i in range(len(wps) - 1):
            sub = self.compute_optimal_route(wps[i], wps[i + 1])
            if not sub:
                response.success = False
                response.message = f'{wps[i]} ile {wps[i+1]} arasında geçerli bağlantı yok.'
                return response
            if full_route:
                full_route.extend(sub[1:])
            else:
                full_route.extend(sub)

        for i in range(len(full_route) - 1):
            x1, y1, _ = self.nodes[full_route[i]]
            x2, y2, _ = self.nodes[full_route[i + 1]]
            total_dist += math.hypot(x2 - x1, y2 - y1)

        self.publish_ros_path(full_route)
        response.success = True
        response.message = f'Rota ({request.route_name}) tanımlandı: {" -> ".join(full_route)}'
        response.total_distance_m = float(total_dist)
        return response

    # =========================================================================
    # YARDIMCI EYLEM FONKSİYONLARI
    # =========================================================================
    def stop_robot(self):
        self.pub_cmd_vel.publish(Twist())

    def command_fork_height(self, height_m: float):
        self.target_fork_height = max(0.0, min(0.18, float(height_m)))
        self.update_fork_effort_control()

    def update_fork_effort_control(self, hold_pos=None):
        """Kapalı çevrim PID + yerçekimi ileri beslemeli çatal kuvvet kontrolcüsü."""
        if hold_pos is not None:
            # Acil stop hidrolik kilidi: mevcut yüksekliği düşürmeden sabit tut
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
            self.fork_err_int = max(-0.4, min(0.4, self.fork_err_int + err * self.control_dt))
            if target_pos <= 0.005:
                ff = 0.0
            else:
                ff = 95.0 if (self.is_loaded or self.phase == 'PICKING_UP') else 50.0
            effort = ff + 650.0 * err + 300.0 * self.fork_err_int - 45.0 * self.fork_vel
            effort = max(-150.0, min(550.0, effort))

        msg = Float64MultiArray()
        msg.data = [float(effort)]
        self.pub_fork.publish(msg)

    def send_plc_request(self, event_type: str, payload: str = '') -> bool:
        if not self.cli_plc.service_is_ready():
            if (time.monotonic() - self.plc_req_start_time) > self.plc_timeout_sec:
                self.state_id = RobotStatus.STATE_FAULT
                self.last_plc_rx = 'HATA: PLC Servisine Bağlanılamadı (Timeout)!'
            return False
        req = PlcCommand.Request()
        req.robot_id = 'TEKNOFEST_FORKLIFT_01'
        req.event_type = event_type
        req.current_node = self.current_node
        req.payload = payload
        self.last_plc_tx = f'{event_type} (Düğüm: {self.current_node})'
        self.plc_req_start_time = time.monotonic()
        self.pending_plc_future = self.cli_plc.call_async(req)
        return True

    # =========================================================================
    # HİBRİT ROTA VE 1.5m ÇİZGİ TAKİP KONTROLCÜSÜ (Madde 3.1.1-4, 7, 8 & Adım 6)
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
                    cmd.angular.z = max(-0.5, min(0.5, 1.8 * yaw_err))
                    self.pub_cmd_vel.publish(cmd)
                    return False

            self.current_node = target_name
            self.segment_start_xy = (tx, ty)
            self.route_index += 1
            if self.route_index >= len(self.active_route):
                self.stop_robot()
                return True
            return False

        # Hedefe 20 cm kala atan2 salınımını önlemek için segment doğrultusuyla yumuşak geçiş
        if dist_to_target < 0.20 and seg_len > 1e-3:
            path_angle = seg_angle
        else:
            path_angle = math.atan2(dy, dx)

        desired_yaw = normalize_angle(path_angle + math.pi) if is_reverse_dock else path_angle
        heading_err = normalize_angle(desired_yaw - self.robot_yaw)
        self.goal_yaw_error_deg = float(abs(math.degrees(heading_err)))

        max_w_eff = 0.55 if self.is_loaded else self.max_w

        turn_in_place_thresh = 0.65 if dist_to_target < 0.15 else 0.25
        if abs(heading_err) > turn_in_place_thresh:
            cmd.linear.x = 0.0
            cmd.angular.z = max(-max_w_eff, min(max_w_eff, 2.0 * heading_err))
            self.pub_cmd_vel.publish(cmd)
            return False

        if is_reverse_dock:
            speed = min(self.dock_v, max(0.06, 0.65 * dist_to_target))
            cmd.linear.x = -speed
            vision_corr = (0.8 * self.line_lat_err + 0.4 * self.line_yaw_err) if self.line_valid else 0.0
            # Geri (-X) sürüşte de sol/sağ sapma için -cte işareti arka ucun şeride dönmesini sağlar
            ang = 2.2 * heading_err - 1.4 * cte + vision_corr
        else:
            speed = min(self.max_v, max(0.08, 0.85 * dist_to_target))
            cmd.linear.x = speed
            ang = 2.0 * heading_err - 1.5 * cte

        cmd.angular.z = max(-max_w_eff, min(max_w_eff, ang))
        self.pub_cmd_vel.publish(cmd)
        return False

    # =========================================================================
    # ANA DURUM MAKİNESİ DÖNGÜSÜ (20 Hz)
    # =========================================================================
    def control_loop(self):
        self.publish_status()

        if self.emergency_stop_active:
            self.state_id = RobotStatus.STATE_EMERGENCY_STOP
            self.plc_req_start_time = time.monotonic()
            self.stop_robot()
            # Hidrolik kilit: E-Stop sırasında asılı yükün yere düşmesini engeller
            self.update_fork_effort_control(hold_pos=self.estop_fork_hold_pos)
            return

        # 20 Hz kapalı çevrim çatal yükseklik takibi (hem otomatik hem manuel modda çalışır)
        self.update_fork_effort_control()

        if self.manual_switch_active:
            return

        if self.obstacle_detected:
            self.plc_req_start_time = time.monotonic()
            self.stop_robot()
            return

        if self.phase not in ('IDLE', 'CHARGING', 'COMPLETED', 'ALL_COMPLETED', 'WAIT_NEXT_MISSION'):
            self.battery_pct = max(5.0, self.battery_pct - self.battery_drain * self.control_dt)

        # Madde 6.2.4: Batarya %20 altına düştüğünde yüksüz ve Sol Bölgedeyse doğrudan şarja git!
        # (Sağ bölgedeyse veya yüklüyse önce yükü bırakıp q6->q5 PLC kapısından geçtikten sonra şarja gider!)
        if (self.battery_pct < self.low_batt_thresh and
                not self.going_to_charger and
                not self.is_loaded and
                not self.is_in_right_zone() and
                self.phase not in (
                    'IDLE', 'ALL_COMPLETED', 'GO_TO_CHARGER', 'CHARGING', 'WAIT_DOOR_RET', 'PASS_DOOR_RET'
                )):
            self.get_logger().warn(
                f'[OTOMATİK ŞARJ] Batarya kritik seviyede (%{self.battery_pct:.1f} < %20)! '
                'Robot yüksüz ve sol bölgede olduğu için doğrudan Şarj İstasyonuna yöneliyor.'
            )
            self.going_to_charger = True
            self.assign_route(self.current_node, 'CHARGER')
            self.phase = 'GO_TO_CHARGER'
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            return

        if self.phase == 'IDLE':
            self.state_id = RobotStatus.STATE_IDLE
            self.command_fork_height(0.0)
            if self.auto_start and self.odom_received:
                self.start_delay_counter += 1
                if self.start_delay_counter >= 40:
                    self.mission_start_time = time.monotonic()
                    self.plc_req_start_time = time.monotonic()
                    self.load_delivered_flag = False
                    self.phase = 'REQUEST_PLC_TASK'
                    self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND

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
                    self.get_logger().info(
                        f'[TÜM GÖREVLER TAMAMLANDI] Toplam {self.completed_missions} palet taşındı. '
                        'Forklift START bekleme alanında hazır.'
                    )
                else:
                    self.state_id = RobotStatus.STATE_FAULT
            elif (time.monotonic() - self.plc_req_start_time) > self.plc_timeout_sec:
                self.pending_plc_future = None
                self.state_id = RobotStatus.STATE_FAULT
                self.last_plc_rx = 'HATA: PLC Görev Yanıtı Zaman Aşımı!'

        elif self.phase == 'GO_TO_PICKUP':
            self.state_id = RobotStatus.STATE_MOVING_UNLOADED
            if self.execute_route_step():
                self.phase = 'PICKING_UP'
                self.phase_timer = 0.0
                self.command_fork_height(0.15)
                self.get_logger().info(
                    f'[YÜK ALMA] {self.pickup_target} noktasında palet çatallarla kaldırılıyor '
                    f'(Konum hatası: {self.goal_pos_error_m*100:.1f} cm, Yön hatası: {self.goal_yaw_error_deg:.1f} deg)...'
                )

        elif self.phase == 'PICKING_UP':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.command_fork_height(0.15)
            self.phase_timer += self.control_dt
            if (self.fork_pos >= 0.135 and self.phase_timer >= 1.5) or self.phase_timer >= 6.0:
                self.get_logger().info(
                    f'[YÜK KALDIRILDI] Çatal yüksekliği: {self.fork_pos*100:.1f} cm ({self.phase_timer:.1f} sn).'
                )
                self.is_loaded = True
                self.assign_route(self.current_node, 'q5', final_yaw=0.0)
                self.phase = 'GO_TO_DOOR_OUT'
                self.state_id = RobotStatus.STATE_MOVING_LOADED

        elif self.phase == 'GO_TO_DOOR_OUT':
            self.state_id = RobotStatus.STATE_MOVING_LOADED
            if self.execute_route_step():
                self.stop_robot()
                self.plc_req_start_time = time.monotonic()
                self.door_open_confirmed = False
                self.phase = 'WAIT_DOOR_OUT'
                self.phase_timer = 0.0
                self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND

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
                elif (time.monotonic() - self.plc_req_start_time) > self.plc_timeout_sec:
                    self.pending_plc_future = None
                    self.state_id = RobotStatus.STATE_FAULT
                    self.last_plc_rx = 'HATA: PLC Kapı (q5) Zaman Aşımı!'
            else:
                self.phase_timer += self.control_dt
                if self.phase_timer >= 2.0:
                    self.door_open_confirmed = False
                    self.assign_route('q5', 'q6', final_yaw=0.0)
                    self.phase = 'PASS_DOOR_OUT'
                    self.state_id = RobotStatus.STATE_MOVING_LOADED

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
                self.get_logger().info(
                    f'[YÜK BIRAKMA] {self.dropoff_target} noktasına yük bırakılıyor '
                    f'(Konum hatası: {self.goal_pos_error_m*100:.1f} cm, Yön hatası: {self.goal_yaw_error_deg:.1f} deg).'
                )

        elif self.phase == 'DROPPING_OFF':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.command_fork_height(0.0)
            self.phase_timer += self.control_dt
            if (self.fork_pos <= 0.015 and self.phase_timer >= 1.5) or self.phase_timer >= 6.0:
                self.get_logger().info(
                    f'[YÜK İNDİRİLDİ] Çatal yüksekliği: {self.fork_pos*100:.1f} cm ({self.phase_timer:.1f} sn).'
                )
                self.is_loaded = False
                self.load_delivered_flag = True
                self.send_plc_request('LOAD_DELIVERED')
                self.pending_plc_future = None
                self.assign_route(self.current_node, 'q6', final_yaw=math.pi)
                self.phase = 'GO_TO_DOOR_RET'
                self.state_id = RobotStatus.STATE_RETURNING_HOME

        elif self.phase == 'GO_TO_DOOR_RET':
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            if self.execute_route_step():
                self.stop_robot()
                self.plc_req_start_time = time.monotonic()
                self.door_open_confirmed = False
                self.phase = 'WAIT_DOOR_RET'
                self.phase_timer = 0.0
                self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND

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
                elif (time.monotonic() - self.plc_req_start_time) > self.plc_timeout_sec:
                    self.pending_plc_future = None
                    self.state_id = RobotStatus.STATE_FAULT
                    self.last_plc_rx = 'HATA: PLC Kapı (q6) Zaman Aşımı!'
            else:
                self.phase_timer += self.control_dt
                if self.phase_timer >= 2.0:
                    self.door_open_confirmed = False
                    self.assign_route('q6', 'q5', final_yaw=math.pi)
                    self.phase = 'PASS_DOOR_RET'
                    self.state_id = RobotStatus.STATE_RETURNING_HOME

        elif self.phase == 'PASS_DOOR_RET':
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            if self.execute_route_step():
                self.send_plc_request('DOOR_PASSED')
                self.pending_plc_future = None
                if self.battery_pct < self.low_batt_thresh:
                    self.get_logger().warn(
                        f'[OTOMATİK ŞARJ] Yük teslim edildi ve kapıdan geçildi. Batarya (%{self.battery_pct:.1f} < %20) '
                        'nedeniyle Şarj İstasyonuna yöneliniyor.'
                    )
                    self.going_to_charger = True
                    self.assign_route('q5', 'CHARGER')
                    self.phase = 'GO_TO_CHARGER'
                else:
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
                self.door_open_confirmed = False
                self.goal_yaw_override = None
                self.load_delivered_flag = False
                self.last_plc_rx = f'MISSION_COMPLETED_ACK (Görev #{self.completed_missions} - Bekleme Noktasına Varıldı)'
                self.state_id = RobotStatus.STATE_IDLE
                self.get_logger().info(
                    f'[GÖREV #{self.completed_missions} TAMAMLANDI] '
                    'Forklift başlangıç/bekleme alanına döndü ve PLC\'ye bildirdi!'
                )
                if self.auto_chain_missions:
                    self.phase = 'WAIT_NEXT_MISSION'
                    self.phase_timer = 0.0
                else:
                    self.phase = 'COMPLETED'

        elif self.phase == 'WAIT_NEXT_MISSION':
            self.state_id = RobotStatus.STATE_IDLE
            self.stop_robot()
            self.phase_timer += self.control_dt
            if self.phase_timer >= self.next_mission_delay_sec:
                self.mission_start_time = time.monotonic()
                self.plc_req_start_time = time.monotonic()
                self.pending_plc_future = None
                self.phase = 'REQUEST_PLC_TASK'
                self.state_id = RobotStatus.STATE_WAITING_PLC_COMMAND

        elif self.phase == 'GO_TO_CHARGER':
            self.state_id = RobotStatus.STATE_RETURNING_HOME
            if self.execute_route_step():
                self.stop_robot()
                self.phase = 'CHARGING'
                self.phase_timer = 0.0
                self.get_logger().info('[OTOMATİK ŞARJ] Şarj istasyonuna kenetlendi. Batarya şarj ediliyor...')

        elif self.phase == 'CHARGING':
            self.state_id = RobotStatus.STATE_IDLE
            self.stop_robot()
            self.battery_pct = min(100.0, self.battery_pct + 15.0 * self.control_dt)
            if self.battery_pct >= 99.5:
                self.battery_pct = 100.0
                self.going_to_charger = False
                if not self.load_delivered_flag and self.pickup_target:
                    self.get_logger().info(
                        f'[OTOMATİK ŞARJ TAMAMLANDI] Batarya %100. Yarım kalan {self.pickup_target} alma görevine devam ediliyor.'
                    )
                    self.assign_route('CHARGER', self.pickup_target)
                    self.phase = 'GO_TO_PICKUP'
                    self.state_id = RobotStatus.STATE_MOVING_UNLOADED
                else:
                    self.get_logger().info('[OTOMATİK ŞARJ TAMAMLANDI] Batarya %100. Başlangıç alanına geçiliyor.')
                    self.assign_route('CHARGER', 'START')
                    self.phase = 'GO_TO_START'
                    self.state_id = RobotStatus.STATE_RETURNING_HOME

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
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

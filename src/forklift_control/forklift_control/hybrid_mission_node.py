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
import numpy as np
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, Float64MultiArray, String
from geometry_msgs.msg import Twist, Vector3, Pose, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Image, JointState
from tf2_ros import TransformBroadcaster
from forklift_interfaces.msg import QrDetection, RfidDetection, RobotStatus
from forklift_interfaces.srv import PlcCommand, SetRoute
from forklift_control.station_randomizer import (
    format_layout_summary,
    load_active_layout,
)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def compute_graduated_speed_scale(dist_m: float, stop_dist_m: float = 0.55, early_dist_m: float = 2.60) -> float:
    """Engel mesafesine göre erken algılama penceresinden duruş mesafesine 3 kademeli hız katsayısı."""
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


def should_bypass_obstacle(path_blocked: bool, obstacle_behind_goal: bool = False) -> bool:
    """Engel rota/hedef koridorunu gerçekte kesmiyorsa veya hedefin arkasındaysa bypass açmaz."""
    if obstacle_behind_goal:
        return False
    return bool(path_blocked)


def should_record_task_video(phase: str, is_docking_approach: bool = False) -> bool:
    """Yalnızca kutuya/istasyona yanaşma, yük alma ve yük bırakma aşamalarında kayıt açık."""
    p = str(phase or '').strip()
    pl = p.lower()
    if p in ('ADV_PICKING_UP', 'PICKING_UP', 'ADV_DROPPING_OFF', 'DROPPING_OFF'):
        return True
    if is_docking_approach and p in ('ADV_MOVING', 'GO_TO_PICKUP', 'GO_TO_DROPOFF'):
        return True
    return pl in {'approach', 'approach_pick', 'pick', 'approach_drop', 'drop'}


def compose_split_camera_frame(front_bgr, rear_bgr, overlay_text: str, pane_w: int = 640, pane_h: int = 480):
    """
    Sol yarıda ön kamera, sağ yarıda arka/çatal kamerası olacak şekilde yatay bölünmüş kare üretir.
    Tek kamera akışı varsa eksik yarı için güvenli yedek görünüm çizerek kaydı kesintisiz sürdürür.
    """
    def _prep_pane(img, empty_label: str):
        if img is not None and getattr(img, 'size', 0) > 0:
            if img.shape[1] != pane_w or img.shape[0] != pane_h:
                return cv2.resize(img, (pane_w, pane_h), interpolation=cv2.INTER_AREA)
            return img.copy()
        blank = np.full((pane_h, pane_w, 3), (18, 24, 34), dtype=np.uint8)
        cv2.putText(
            blank, empty_label, (pane_w // 2 - 155, pane_h // 2),
            cv2.FONT_HERSHEY_SIMPLEX, 0.72, (160, 180, 205), 2, cv2.LINE_AA
        )
        return blank

    left_pane = _prep_pane(front_bgr, 'ON KAMERA BEKLENIYOR')
    right_pane = _prep_pane(rear_bgr, 'ARKA KAMERA BEKLENIYOR')

    combined = np.hstack((left_pane, right_pane))
    total_w = combined.shape[1]

    # Orta dikey ayırıcı
    cv2.line(combined, (pane_w, 36), (pane_w, pane_h), (255, 220, 0), 2)

    # Üst telemetri şeridi (saat, (x, y), aşama, istasyon)
    cv2.rectangle(combined, (0, 0), (total_w, 36), (12, 18, 28), -1)
    cv2.putText(
        combined, overlay_text, (12, 24),
        cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 235, 255), 2, cv2.LINE_AA
    )

    # Alt sol/sağ kamera etiketleri
    cv2.rectangle(combined, (8, pane_h - 30), (195, pane_h - 6), (12, 18, 28), -1)
    cv2.putText(
        combined, 'SOL: ON KAMERA', (14, pane_h - 13),
        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (125, 235, 255), 1, cv2.LINE_AA
    )
    cv2.rectangle(combined, (pane_w + 8, pane_h - 30), (pane_w + 275, pane_h - 6), (12, 18, 28), -1)
    cv2.putText(
        combined, 'SAG: ARKA / CATAL KAMERASI', (pane_w + 14, pane_h - 13),
        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (135, 255, 175), 1, cv2.LINE_AA
    )
    return combined


def evaluate_route_obstacle_corridor(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    front_points_lidar,
    route_xy_remaining,
    corridor_half_width: float = 0.48,
    stop_dist: float = 0.55,
    early_dist: float = 2.60,
    hard_stop_dist: float = 15.0,
    hard_stop_thresh: float = 0.28,
) -> dict:
    """
    Ön LiDAR noktalarını harita koordinatına çevirip kalan rota koridoru ile kesiştirir.
    - Engel koridor dışındaysa veya hedefin/dönüş düğümünün arkasındaysa bypass açılmaz.
    - Ön tampon emniyet sınırı (hard_stop_thresh / 0.18 m LiDAR) her koşulda korunur.
    """
    c = math.cos(robot_yaw)
    s = math.sin(robot_yaw)
    hard_stop = math.isfinite(hard_stop_dist) and (hard_stop_dist <= hard_stop_thresh)

    # Kalan rota segmentlerini oluştur
    pts = [(float(robot_x), float(robot_y))]
    for wx, wy in (route_xy_remaining or []):
        if math.hypot(wx - pts[-1][0], wy - pts[-1][1]) > 0.03:
            pts.append((float(wx), float(wy)))
    if len(pts) < 2:
        pts.append((robot_x + early_dist * c, robot_y + early_dist * s))

    segments = []
    cum = 0.0
    max_lookahead = early_dist + 0.65
    for idx in range(len(pts) - 1):
        ax, ay = pts[idx]
        bx, by = pts[idx + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len < 1e-3:
            continue
        segments.append((ax, ay, bx, by, seg_len, (bx - ax) / seg_len, (by - ay) / seg_len, cum, idx == len(pts) - 2))
        cum += seg_len
        if cum >= max_lookahead:
            break

    if not segments:
        return {
            'path_blocked': False,
            'obstacle_behind_goal': False,
            'hard_stop': hard_stop,
            'min_route_obs_dist': hard_stop_dist if hard_stop else 15.0,
            'blocking_point': None,
            'speed_scale': 0.0 if hard_stop else 1.0,
        }

    path_blocked = False
    saw_behind_goal = False
    min_route_obs_dist = float('inf')
    blocking_point = None
    closest_corridor_pt = None

    for pt in (front_points_lidar or []):
        try:
            lx = float(pt[0])
            ly = float(pt[1])
        except Exception:
            continue
        # LiDAR base_link +0.20 m öndedir
        wx = robot_x + (0.20 + lx) * c - ly * s
        wy = robot_y + (0.20 + lx) * s + ly * c

        hit_any_segment = False
        for (ax, ay, _bx, _by, seg_len, ux, uy, cum_len, is_last_seg) in segments:
            dx = wx - ax
            dy = wy - ay
            s_proj = dx * ux + dy * uy
            lat = abs(-dx * uy + dy * ux)
            if lat > corridor_half_width:
                continue
            s_max = seg_len + (0.05 if is_last_seg else 0.18)
            if 0.0 <= s_proj <= s_max:
                hit_any_segment = True
                route_dist = max(0.0, cum_len + s_proj - 0.20)
                if route_dist < min_route_obs_dist:
                    min_route_obs_dist = route_dist
                    closest_corridor_pt = (wx, wy)
                if route_dist <= stop_dist:
                    path_blocked = True
                    if blocking_point is None or route_dist <= min_route_obs_dist + 1e-6:
                        blocking_point = (wx, wy)

        if not hit_any_segment:
            # İlk segmentin uzantısında (hedefin/dönüşün arkasında) mı kontrol et
            ax, ay, _bx, _by, seg_len, ux, uy, _cum_len, _is_last = segments[0]
            dx = wx - ax
            dy = wy - ay
            s_proj = dx * ux + dy * uy
            lat = abs(-dx * uy + dy * ux)
            if lat <= corridor_half_width and s_proj > (seg_len + 0.05) and s_proj <= (early_dist + 0.65):
                saw_behind_goal = True

    if hard_stop:
        min_eff = min(min_route_obs_dist, hard_stop_dist)
        speed_scale = 0.0
    else:
        min_eff = min_route_obs_dist
        speed_scale = 0.0 if path_blocked else compute_graduated_speed_scale(
            min_route_obs_dist, stop_dist, early_dist
        )

    obstacle_behind_goal = bool(saw_behind_goal and not path_blocked)
    return {
        'path_blocked': bool(path_blocked),
        'obstacle_behind_goal': obstacle_behind_goal,
        'hard_stop': bool(hard_stop),
        'min_route_obs_dist': float(min_eff if math.isfinite(min_eff) else 15.0),
        'blocking_point': blocking_point or closest_corridor_pt,
        'speed_scale': float(speed_scale),
    }


def _point_clear_of_arena_and_obstacles(px: float, py: float, active_obstacles, obs_xy=None) -> bool:
    """Noktanın arena duvarları, orta bölme duvarı ve diğer aktif engellerden emniyetli uzaklıkta olduğunu doğrular."""
    if px < -6.30 or px > 6.30 or py < -3.90 or py > 3.90:
        return False
    # Orta bölme duvarı (kapı açıklığı y in [-1.80, -0.20] hariç)
    if abs(px) < 0.80 and (py > -0.32 or py < -1.68):
        return False
    if obs_xy is not None:
        if math.hypot(px - obs_xy[0], py - obs_xy[1]) < 0.72:
            return False
    for o in (active_obstacles or []):
        try:
            ox = float(o.get('x'))
            oy = float(o.get('y'))
            if obs_xy is not None and math.hypot(ox - obs_xy[0], oy - obs_xy[1]) < 0.45:
                continue
            if math.hypot(px - ox, py - oy) < 0.68:
                return False
        except Exception:
            continue
    return True


def _sample_route_point_at_distance(robot_x: float, robot_y: float, route_xy_remaining, target_dist: float, fallback_ux: float, fallback_uy: float):
    """Hedef rota hattı üzerinde belirtilen ileri mesafedeki projeksiyon noktasını döndürür."""
    pts = [(float(robot_x), float(robot_y))]
    for wx, wy in (route_xy_remaining or []):
        if math.hypot(wx - pts[-1][0], wy - pts[-1][1]) > 0.03:
            pts.append((float(wx), float(wy)))
    if len(pts) < 2:
        return (
            max(-6.25, min(6.25, robot_x + target_dist * fallback_ux)),
            max(-3.85, min(3.85, robot_y + target_dist * fallback_uy)),
        )

    rem = max(0.20, float(target_dist))
    for idx in range(len(pts) - 1):
        ax, ay = pts[idx]
        bx, by = pts[idx + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len < 1e-3:
            continue
        if rem <= seg_len:
            frac = rem / seg_len
            return (ax + frac * (bx - ax), ay + frac * (by - ay))
        rem -= seg_len
    return pts[-1]


def compute_wide_side_bypass(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    obs_x: float,
    obs_y: float,
    route_xy_remaining=None,
    side_left_clear: float = 15.0,
    side_right_clear: float = 15.0,
    front_left_clear: float = 15.0,
    front_right_clear: float = 15.0,
    active_obstacles=None,
    robot_width: float = 0.72,
    fork_margin: float = 0.25,
    safety_margin: float = 0.45,
    fork_tail_overhang: float = 1.05,
    extra_lat: float = 0.0,
    extra_clear: float = 0.0,
):
    """
    Engelin hemen arkasına/köşesine kıvrılmadan yan koridordan güvenli ara noktalar üretip
    hedef hattına yumuşak açıyla bağlanan bypass rotası hesaplar.
    Çatal/yük kuyruk çıkıntısı (fork_tail_overhang) ve yüklü emniyet payı zorunlu olarak eklenir.
    Dönüş: (side_name, waypoints[(x, y), ...], chosen_offset)
    """
    # Hedef hattı doğrultusu
    line_ux = math.cos(robot_yaw)
    line_uy = math.sin(robot_yaw)
    if route_xy_remaining:
        for wx, wy in route_xy_remaining:
            d = math.hypot(wx - robot_x, wy - robot_y)
            if d > 0.30:
                line_ux = (wx - robot_x) / d
                line_uy = (wy - robot_y) / d
                break

    left_nx, left_ny = -line_uy, line_ux
    right_nx, right_ny = line_uy, -line_ux

    obs_along = max(0.55, (obs_x - robot_x) * line_ux + (obs_y - robot_y) * line_uy)
    base_offset = (robot_width * 0.5) + fork_margin + safety_margin + max(0.0, extra_lat)
    candidate_offsets = [
        max(1.25 + extra_lat, base_offset + 0.19),
        max(1.10 + extra_lat * 0.5, base_offset + 0.04),
        0.95,
    ]

    entry_along = max(0.0, obs_along - 0.85)
    pass_along = obs_along + 0.55
    # Çatal/yük kuyruğu (1.05 m boş / 1.12 m yüklü) engelin arka köşesini tamamen geçmeden içeri kırılmaz
    clear_along = obs_along + max(1.55, fork_tail_overhang + 0.52) + max(0.0, extra_clear)
    rejoin_along = clear_along + 0.80  # Hedef hattına yumuşak diyagonal yeniden bağlanma

    obs_xy = (obs_x, obs_y)
    best = None

    for side_name, nx, ny, sc_side, sc_front in (
        ('sol', left_nx, left_ny, side_left_clear, front_left_clear),
        ('sağ', right_nx, right_ny, side_right_clear, front_right_clear),
    ):
        for d_lat in candidate_offsets:
            wp_entry = (
                robot_x + entry_along * line_ux + d_lat * nx,
                robot_y + entry_along * line_uy + d_lat * ny,
            )
            wp_pass = (
                robot_x + pass_along * line_ux + d_lat * nx,
                robot_y + pass_along * line_uy + d_lat * ny,
            )
            wp_clear = (
                robot_x + clear_along * line_ux + d_lat * nx,
                robot_y + clear_along * line_uy + d_lat * ny,
            )
            wp_rejoin = _sample_route_point_at_distance(
                robot_x, robot_y, route_xy_remaining, rejoin_along, line_ux, line_uy
            )
            # Rejoin noktası engelin çok yakınına düşüyorsa hedef hattı boyunca ileri taşı
            if math.hypot(wp_rejoin[0] - obs_x, wp_rejoin[1] - obs_y) < 0.95:
                wp_rejoin = (
                    max(-6.25, min(6.25, robot_x + (obs_along + 1.95) * line_ux)),
                    max(-3.85, min(3.85, robot_y + (obs_along + 1.95) * line_uy)),
                )

            wps = [wp_entry, wp_pass, wp_clear, wp_rejoin]
            # Tüm ara noktaları ve segment orta noktalarını duvar + engel çarpışmasına karşı doğrula
            valid = True
            prev_pt = (robot_x, robot_y)
            for idx, wp in enumerate(wps):
                if not _point_clear_of_arena_and_obstacles(wp[0], wp[1], active_obstacles, obs_xy=obs_xy):
                    valid = False
                    break
                mid_x = 0.5 * (prev_pt[0] + wp[0])
                mid_y = 0.5 * (prev_pt[1] + wp[1])
                # İlk adımın orta noktası robotun önündeki engele uzak kalmalı, son adım arkadan bağlanır
                mid_obs = obs_xy if idx in (0, 1, 2) else None
                if not _point_clear_of_arena_and_obstacles(mid_x, mid_y, active_obstacles, obs_xy=mid_obs):
                    valid = False
                    break
                prev_pt = wp

            if not valid:
                continue

            corridor_clear = min(float(sc_side), float(sc_front))
            score = corridor_clear + 0.45 * d_lat
            if best is None or score > best[0]:
                best = (score, side_name, wps, d_lat)

    if best is not None:
        return best[1], best[2], best[3]

    # En dar yedek çözüm (arena sınırlarına güvenli sıkıştırma ile)
    use_left = (side_left_clear >= side_right_clear)
    nx, ny = (left_nx, left_ny) if use_left else (right_nx, right_ny)
    side_name = 'sol' if use_left else 'sağ'
    d_lat = 0.92
    clamp = lambda x, y: (max(-6.25, min(6.25, x)), max(-3.85, min(3.85, y)))
    wp1 = clamp(robot_x + d_lat * nx, robot_y + d_lat * ny)
    wp2 = clamp(robot_x + (obs_along + 0.55) * line_ux + d_lat * nx, robot_y + (obs_along + 0.55) * line_uy + d_lat * ny)
    wp3 = clamp(robot_x + (obs_along + 1.45) * line_ux + d_lat * nx, robot_y + (obs_along + 1.45) * line_uy + d_lat * ny)
    wp4 = clamp(*_sample_route_point_at_distance(robot_x, robot_y, route_xy_remaining, obs_along + 2.15, line_ux, line_uy))
    return side_name, [wp1, wp2, wp3, wp4], d_lat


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

    RIGHT_ZONE_NODES = {
        'q6', 'D4', 'D5', 'q9', 'q8', 'D6', 'q7',
        'SCAN_R1', 'SCAN_R2', 'SCAN_R3', 'R1', 'R2', 'R3',
        'D', 'E', 'F', 'B1', 'B2', 'B3',
    }

    def __init__(self):
        super().__init__('hybrid_mission_node')

        self.declare_parameter('spawn_x', -5.2)
        self.declare_parameter('spawn_y', -2.15)
        self.declare_parameter('spawn_yaw', 1.57079632679)
        self.declare_parameter('publish_map_odom_tf', True)
        self.declare_parameter('auto_start_mission', True)
        self.declare_parameter('auto_chain_missions', True)
        self.declare_parameter('next_mission_delay_sec', 0.8)
        self.declare_parameter('mission_mode', 'advanced_abcd')
        self.declare_parameter('mission_config_file', '')
        self.declare_parameter('rated_payload_kg', 75.0)
        self.declare_parameter('max_linear_speed', 0.78)
        self.declare_parameter('docking_speed', 0.30)
        self.declare_parameter('max_angular_speed', 1.20)
        self.declare_parameter('position_tolerance_m', 0.035)
        self.declare_parameter('heading_tolerance_deg', 2.0)
        self.declare_parameter('battery_drain_per_sec', 0.12)
        self.declare_parameter('low_battery_threshold', 20.0)
        self.declare_parameter('idle_to_charger_sec', 10.0)
        self.declare_parameter('plc_timeout_sec', 5.0)
        self.declare_parameter('obstacle_wait_before_bypass_sec', 15.0)
        self.declare_parameter('obstacle_snapshot_delay_sec', 2.0)
        self.declare_parameter('warning_beep_interval_sec', 2.0)
        self.declare_parameter('early_detect_distance_m', 2.60)
        self.declare_parameter('corridor_half_width_m', 0.48)
        self.declare_parameter('video_record_dir', '')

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
        self.idle_to_charger_sec = max(1.0, float(self.get_parameter('idle_to_charger_sec').value))
        self.plc_timeout_sec = float(self.get_parameter('plc_timeout_sec').value)
        self.bypass_wait_limit = float(self.get_parameter('obstacle_wait_before_bypass_sec').value)
        self.snapshot_delay_sec = float(self.get_parameter('obstacle_snapshot_delay_sec').value)
        self.beep_interval_sec = float(self.get_parameter('warning_beep_interval_sec').value)
        self.early_detect_dist = float(self.get_parameter('early_detect_distance_m').value)
        self.corridor_half_width = float(self.get_parameter('corridor_half_width_m').value)
        rec_dir_param = str(self.get_parameter('video_record_dir').value).strip()
        self.video_record_dir = rec_dir_param if rec_dir_param else os.path.expanduser('~/forklift_kayitlar')
        self.obs_stop_dist = 0.55
        self.obs_resume_dist = 0.68
        self.hard_stop_thresh = 0.28

        # Her simülasyon açılışında rastgele üretilen A, B, C, D, E, F istasyon düzenini yükle
        self.station_layout = load_active_layout()
        self._build_topology_from_layout(self.station_layout)

        # Durum değişkenleri
        self.state_id = RobotStatus.STATE_IDLE
        self.prev_state_before_stop = RobotStatus.STATE_IDLE
        self.manual_switch_active = False
        self.emergency_stop_active = False
        self.obstacle_detected = False
        self.raw_obstacle_stop = False
        self.obstacle_slow = False
        self.raw_speed_scale = 1.0
        self.corridor_speed_scale = 1.0
        self.min_obstacle_dist = 15.0
        self.side_left_clear = 15.0
        self.side_right_clear = 15.0
        self.front_left_clear = 15.0
        self.front_right_clear = 15.0
        self.latest_obstacle_info = None
        self.latest_obstacle_info_time = 0.0
        self.last_corridor_eval = {
            'path_blocked': False,
            'obstacle_behind_goal': False,
            'hard_stop': False,
            'min_route_obs_dist': 15.0,
            'blocking_point': None,
            'speed_scale': 1.0,
        }
        self.current_blocking_xy = None
        self.bypass_obstacle_xy = None
        self.active_obstacles = {}  # id -> {'id', 'model_name', 'x', 'y', 'active'}

        self.is_loaded = False
        self.battery_pct = 100.0
        self.pack_voltage_v = 52.0
        self.pack_current_a = 2.4
        self.going_to_charger = False
        self.idle_since_mono = None
        self.idle_charge_triggered = False
        self.charging_completed = False
        self.charge_status_text = 'Normal'
        self.load_delivered_flag = False
        self.dropoff_retreat_until = 0.0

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

        # Çizgi üstü düz hizalanma kilidi kırıcı, esnek duruş ve salınım/takılma toparlayıcı
        self.rear_clear = 15.0
        self.line_alignment_breakout_active = False
        self.line_breakout_until = 0.0
        self.stance_mode = 'NORMAL'  # NORMAL, LINE_OBSTACLE_BREAKOUT, FLEX_OFFSET, SAFE_ANGLED_HOLD
        self.flexible_stance_until = 0.0
        self.loop_recovery_count = 0
        self.last_heading_err_sign = 0
        self.heading_flip_times = []
        self.progress_anchor_xy = (self.spawn_x, self.spawn_y)
        self.progress_anchor_t = time.monotonic()
        self.stance_pub_tick = 0

        # Yumuşak hızlanma ve yeniden bağlanma rampası
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.resume_ramp_until = 0.0

        self.bridge = CvBridge()
        self.latest_front_bgr = None
        self.latest_rear_bgr = None
        self.sub_front_cam = None
        self.sub_rear_cam = None
        self.task_cam_gate_active = False
        self.video_recording_active = False
        self.video_writer = None
        self.video_filepath = ''
        self.video_stage = ''
        self.video_station = ''
        self.video_frame_count = 0
        self.video_start_mono = 0.0
        self.video_last_log_mono = 0.0
        self.video_last_frame_mono = 0.0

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
        self.rf_target_by_station = {}
        self.rf_next_pickup_by_station = {}
        self.scanned_rf_records = {}
        self.discovered_slots = {}   # slot ('L1'..'R3') -> {'slot','station','role','tag_id','match_code','cargo_code','priority'}
        self.rf_matched_pairs = {}
        self.dropoff_zone_rules = {}
        self.rf_plan_built = False
        self.rf_decision_history = []
        self.latest_rf_decision = {
            'tag_id': '-',
            'source_station': 'START',
            'role': 'scouting',
            'resolved_target': 'SCAN_L1 [?]',
            'match_code': '?',
            'cargo_code': '?',
            'reason': 'A-F etiketleri gizli (?); araç boşken önce L1-L3 alım, ardından kapıdan geçip R1-R3 teslim RF etiketlerini tarayacak.',
            'timestamp': time.strftime('%H:%M:%S'),
        }
        self.picked_stations = set()
        self.delivered_stations = set()
        self._slam_check_mono = 0.0
        self._slam_toolbox_active = False

        self.plc_connected = False
        self.last_plc_tx = 'Hazır'
        self.last_plc_rx = 'Başlatılıyor...'
        self.pending_plc_future = None
        self.plc_req_start_time = time.monotonic()

        self._load_advanced_mission_config()

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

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
        self.pub_stance = self.create_publisher(String, '/safety/stance_state', latched_qos)
        self.pub_layout = self.create_publisher(String, '/mission/station_layout', latched_qos)
        self.pub_rf_decision = self.create_publisher(String, '/mission/rf_decision', latched_qos)
        self.pub_cam_gate = self.create_publisher(Bool, '/camera/task_active', latched_qos)
        self.pub_cam_gate.publish(Bool(data=False))
        self._publish_station_layout()
        self._publish_rf_decision()

        # Abonelikler
        self.create_subscription(Odometry, '/localization/odom', self.loc_odom_cb, 20)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.odom_cb, 20)
        self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 20)
        self.create_subscription(QrDetection, '/perception/qr_detection', self.qr_cb, 10)
        self.create_subscription(RfidDetection, '/rfid/detection', self.rfid_cb, 20)
        self.create_subscription(String, '/rfid/history_json', self.rfid_history_cb, latched_qos)
        self.create_subscription(Vector3, '/perception/line_error', self.line_cb, 10)
        self.create_subscription(Bool, '/safety/obstacle_stop', self.obstacle_cb, 10)
        self.create_subscription(Bool, '/safety/obstacle_slow', self.obstacle_slow_cb, 10)
        self.create_subscription(Float32, '/safety/speed_scale', self.speed_scale_cb, 10)
        self.create_subscription(Float32, '/safety/min_obstacle_distance', self.obstacle_dist_cb, 10)
        self.create_subscription(Vector3, '/safety/side_clearances', self.side_clear_cb, 10)
        self.create_subscription(String, '/safety/obstacle_info', self.obstacle_info_cb, 10)
        self.create_subscription(String, '/safety/active_obstacles', self.active_obstacles_cb, latched_qos)
        self.create_subscription(String, '/safety/obstacle_cleared', self.obstacle_cleared_cb, 10)
        # Ön kamera başlangıçta kapalıdır; yalnızca yanaşma/yük alma/bırakma veya kısa Engel Bildirimi karesinde açılır.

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
            f'başlangıç keşif adımı: {len(self.mission_steps)}, kapasite: {self.rated_payload_kg:.0f} kg).'
        )
        self.get_logger().info(
            f'[GİZLİ A-F KEŞİF MODU] Seed={self.station_layout.get("seed")} | '
            'Tüm A-F istasyonları (?) gizli başlatıldı; araç boşken L1-L3 ve kapı sonrası R1-R3 RF etiketlerini tarayarak harfleri ve eşleşmeleri keşfedecek.'
        )

    SLOT_GEOMETRY = {
        'L1': {'role': 'pickup',  'qr': 'q2', 'scan_node': 'SCAN_L1', 'scan_x': -5.20, 'scan_y':  1.75, 'scan_yaw':  1.570796, 'dock_x': -5.20, 'dock_y':  2.50, 'dock_yaw': -1.570796, 'pad_x': -5.20, 'pad_y':  3.28},
        'L2': {'role': 'pickup',  'qr': 'q3', 'scan_node': 'SCAN_L2', 'scan_x': -3.60, 'scan_y':  1.75, 'scan_yaw':  1.570796, 'dock_x': -3.60, 'dock_y':  2.50, 'dock_yaw': -1.570796, 'pad_x': -3.60, 'pad_y':  3.28},
        'L3': {'role': 'pickup',  'qr': 'q4', 'scan_node': 'SCAN_L3', 'scan_x': -2.00, 'scan_y':  1.75, 'scan_yaw':  1.570796, 'dock_x': -2.00, 'dock_y':  2.50, 'dock_yaw': -1.570796, 'pad_x': -2.00, 'pad_y':  3.28},
        'R1': {'role': 'dropoff', 'qr': 'q9', 'scan_node': 'SCAN_R1', 'scan_x':  4.45, 'scan_y':  2.20, 'scan_yaw':  0.000000, 'dock_x':  5.20, 'dock_y':  2.20, 'dock_yaw':  3.141593, 'pad_x':  5.95, 'pad_y':  2.20},
        'R2': {'role': 'dropoff', 'qr': 'q8', 'scan_node': 'SCAN_R2', 'scan_x':  4.45, 'scan_y': -1.00, 'scan_yaw':  0.000000, 'dock_x':  5.20, 'dock_y': -1.00, 'dock_yaw':  3.141593, 'pad_x':  5.95, 'pad_y': -1.00},
        'R3': {'role': 'dropoff', 'qr': 'q7', 'scan_node': 'SCAN_R3', 'scan_x':  4.45, 'scan_y': -3.20, 'scan_yaw':  0.000000, 'dock_x':  5.20, 'dock_y': -3.20, 'dock_yaw':  3.141593, 'pad_x':  5.95, 'pad_y': -3.20},
    }

    def _build_topology_from_layout(self, layout: dict):
        """Başlangıçta yalnızca fiziksel parkur ve tarama düğümlerini kurar; A-F harfleri RF okundukça eklenir."""
        self.nodes = {
            'START':   (-5.20, -2.15,  1.570796),
            'CHARGER': (-6.15, -2.15,  1.570796),
            'q1':      (-5.20, -1.55,  1.570796),
            'D1':      (-5.20, -1.00,  0.000000),
            'D2':      (-3.60, -1.00,  0.000000),
            'D3':      (-2.00, -1.00,  0.000000),
            'q2':      (-5.20,  1.00, -1.570796),
            'q3':      (-3.60,  1.00, -1.570796),
            'q4':      (-2.00,  1.00, -1.570796),
            'q5':      (-1.30, -1.00,  0.000000),
            'q6':      ( 1.30, -1.00,  0.000000),
            'D4':      ( 2.20, -1.00,  0.000000),
            'D5':      ( 2.20,  2.20,  0.000000),
            'q9':      ( 3.70,  2.20,  3.141593),
            'q8':      ( 3.70, -1.00,  3.141593),
            'D6':      ( 2.20, -3.20,  0.000000),
            'q7':      ( 3.70, -3.20,  3.141593),
            # Klasik legacy_plc uyumluluk takma adları
            'A1':      (-5.20,  2.50, -1.570796),
            'A2':      (-3.60,  2.50, -1.570796),
            'A3':      (-2.00,  2.50, -1.570796),
            'B1':      ( 5.20,  2.20,  3.141593),
            'B2':      ( 5.20, -1.00,  3.141593),
            'B3':      ( 5.20, -3.20,  3.141593),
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
        self.reverse_dock_segments = {
            ('q2', 'A1'), ('q3', 'A2'), ('q4', 'A3'),
            ('q9', 'B1'), ('q8', 'B2'), ('q7', 'B3'),
        }

        for slot_key, geo in self.SLOT_GEOMETRY.items():
            qr = geo['qr']
            sc = geo['scan_node']
            self.nodes[sc] = (geo['scan_x'], geo['scan_y'], geo['scan_yaw'])
            self.edges.setdefault(qr, []).append(sc)
            self.edges[sc] = [qr]

            self.nodes[slot_key] = (geo['dock_x'], geo['dock_y'], geo['dock_yaw'])
            self.edges.setdefault(qr, []).append(slot_key)
            self.edges[slot_key] = [qr]
            self.reverse_dock_segments.add((qr, slot_key))

    def _register_discovered_slot(self, slot_key: str, station_name: str, role: str, tag_id: str, match_code: str, cargo_code: str, priority: int):
        """Fiziksel slot üzerindeki gizli RF etiketi okunduğunda harfi açığa çıkarır ve topolojiye bağlar."""
        if slot_key not in self.SLOT_GEOMETRY or not station_name:
            return
        geo = self.SLOT_GEOMETRY[slot_key]
        already = slot_key in self.discovered_slots
        entry = {
            'slot': slot_key,
            'station': station_name,
            'role': role or geo['role'],
            'tag_id': tag_id,
            'match_code': match_code or '-',
            'cargo_code': cargo_code or f'YUK-{station_name}',
            'priority': int(priority or 1),
            'qr': geo['qr'],
            'dock_x': geo['dock_x'],
            'dock_y': geo['dock_y'],
            'dock_yaw': geo['dock_yaw'],
            'pad_x': geo['pad_x'],
            'pad_y': geo['pad_y'],
            'discovered_at': time.strftime('%H:%M:%S'),
        }
        self.discovered_slots[slot_key] = entry

        # Keşfedilen harfi (A..F) fiziksel slota bağla
        qr = geo['qr']
        self.nodes[station_name] = (geo['dock_x'], geo['dock_y'], geo['dock_yaw'])
        if station_name not in self.edges.get(qr, []):
            self.edges.setdefault(qr, []).append(station_name)
        self.edges[station_name] = [qr]
        self.reverse_dock_segments.add((qr, station_name))

        if entry['role'] == 'dropoff':
            self.dropoff_zone_rules[station_name] = {
                'station': station_name,
                'slot': slot_key,
                'rfid_tag': tag_id,
                'match_code': entry['match_code'],
                'cargo_code': entry['cargo_code'],
                'occupied': (station_name in self.delivered_stations),
            }

        if not already:
            self.get_logger().info(
                f'[RF KEŞİF {len(self.discovered_slots)}/6] Slot {slot_key} tarandı -> '
                f'Gizli harf açığa çıktı: {station_name} ({entry["role"]}) | '
                f'Kod={entry["match_code"]} | Yük={entry["cargo_code"]} | P{entry["priority"]}'
            )
            self._record_rf_decision(
                tag_id, slot_key, f'discover_{entry["role"]}', station_name,
                f'Slot {slot_key} RF keşfi ({len(self.discovered_slots)}/6): '
                f'Gizli harf={station_name}, Eşleşme={entry["match_code"]}, Yük={entry["cargo_code"]}.',
                match_code=entry['match_code'], cargo_code=entry['cargo_code'],
            )
        self._publish_station_layout()

    def _build_dynamic_delivery_plan_from_scanned_rf(self):
        """
        Boş keşif turu bittikten sonra (L1-L3 ve R1-R3 tarandıktan sonra)
        okunan RF etiketlerini match_code / öncelik / doluluk kuralına göre eşleştirir
        ve canlı dağıtım görev kuyruğunu oluşturur.
        """
        # Eksik kalan slot varsa güvenlik yedek tamamlaması (yalnızca sim RFID kapalıysa devreye girer)
        if len(self.discovered_slots) < 6:
            for st_name, st in (self.station_layout.get('stations') or {}).items():
                sk = st.get('slot', '')
                if sk and sk not in self.discovered_slots:
                    self._register_discovered_slot(
                        sk, st_name, str(st.get('role', '')), str(st.get('rfid_tag', f'RFID-ST-{st_name}')),
                        str(st.get('match_code', '')), str(st.get('cargo_code', '')), int(st.get('priority', 1)),
                    )

        pickups = [v for v in self.discovered_slots.values() if v['role'] == 'pickup']
        dropoffs = [v for v in self.discovered_slots.values() if v['role'] == 'dropoff']
        # Öncelik + harf sırasına göre (A -> B -> C) alım sırası
        pickups.sort(key=lambda x: (int(x.get('priority', 9)), x.get('station', 'Z')))

        used_dropoffs = set(self.delivered_stations)
        new_steps = []
        summary_pairs = []

        for idx, pk in enumerate(pickups, start=1):
            p_name = pk['station']
            m_code = pk.get('match_code', '')
            c_code = pk.get('cargo_code', '')
            chosen_drop = None
            method = ''

            for dr in dropoffs:
                if dr['station'] in used_dropoffs:
                    continue
                if m_code and dr.get('match_code') == m_code:
                    chosen_drop = dr
                    method = f'match_code ({m_code}) eşleşmesi'
                    break
            if chosen_drop is None:
                for dr in dropoffs:
                    if dr['station'] in used_dropoffs:
                        continue
                    if c_code and dr.get('cargo_code') == c_code:
                        chosen_drop = dr
                        method = f'cargo_code ({c_code}) eşleşmesi'
                        break
            if chosen_drop is None:
                for dr in dropoffs:
                    if dr['station'] not in used_dropoffs:
                        chosen_drop = dr
                        method = 'müsait teslim alanı önceliği'
                        break

            if chosen_drop is None:
                continue

            d_name = chosen_drop['station']
            used_dropoffs.add(d_name)
            self.rf_target_by_station[p_name] = d_name
            self.rf_matched_pairs[p_name] = {
                'source': p_name,
                'source_slot': pk['slot'],
                'target': d_name,
                'target_slot': chosen_drop['slot'],
                'tag_id': pk['tag_id'],
                'dropoff_tag_id': chosen_drop['tag_id'],
                'cargo_code': c_code,
                'match_code': m_code,
                'priority': int(pk.get('priority', idx)),
                'method': method,
                'status': 'PLANLANDI',
                'matched_at': time.strftime('%H:%M:%S'),
            }
            summary_pairs.append(f'{p_name}@{pk["slot"]}[{m_code}]->{d_name}@{chosen_drop["slot"]}')

            new_steps.append({
                'stage': 4,
                'label': f'Dağıtım {idx}/3: {p_name} ({pk["slot"]}) Yük Alımı [{m_code}]',
                'action': 'pickup',
                'station': p_name,
                'pallet': f'pallet_{p_name}',
                'expected_rfid': pk['tag_id'],
            })
            new_steps.append({
                'stage': 4,
                'label': f'Dağıtım {idx}/3: {p_name} -> {d_name} ({chosen_drop["slot"]}) Teslimat [{m_code}]',
                'action': 'dropoff',
                'station': d_name,
                'pallet': f'pallet_{p_name}',
                'expected_rfid': chosen_drop['tag_id'],
            })

        new_steps.append({
            'stage': 5,
            'label': 'Görev Sonu: Başlangıç Alanına Dönüş',
            'action': 'visit',
            'station': 'START',
        })

        self.rf_plan_built = True
        self.mission_steps.extend(new_steps)
        plan_txt = ' | '.join(summary_pairs)
        self._record_rf_decision(
            'RF-PLAN', 'ALL-6', 'plan', ' -> '.join([p['station'] for p in pickups]),
            f'6/6 gizli RF keşfi tamamlandı; çalışma anında eşleşen dağıtım rotası: {plan_txt}',
            match_code='6/6', cargo_code='3 YÜK',
        )
        self._publish_station_layout()

    def _publish_station_layout(self):
        """Yalnızca RF ile keşfedilmiş slotların harflerini yayınlar; okunmayan slotlar '?' olarak gizli kalır."""
        slots_pub = {}
        revealed_stations = {}
        for sk, geo in self.SLOT_GEOMETRY.items():
            disc = self.discovered_slots.get(sk)
            if disc is not None:
                st_name = disc['station']
                matched = self.rf_matched_pairs.get(st_name)
                entry = {
                    'slot': sk,
                    'role': disc['role'],
                    'revealed': True,
                    'station': st_name,
                    'match_code': disc['match_code'],
                    'cargo_code': disc['cargo_code'],
                    'priority': disc['priority'],
                    'target_station': (matched or {}).get('target', ''),
                    'pad_x': geo['pad_x'],
                    'pad_y': geo['pad_y'],
                    'dock_x': geo['dock_x'],
                    'dock_y': geo['dock_y'],
                }
                slots_pub[sk] = entry
                revealed_stations[st_name] = dict(entry)
            else:
                slots_pub[sk] = {
                    'slot': sk,
                    'role': geo['role'],
                    'revealed': False,
                    'station': '?',
                    'match_code': '?',
                    'cargo_code': '?',
                    'priority': 0,
                    'target_station': '',
                    'pad_x': geo['pad_x'],
                    'pad_y': geo['pad_y'],
                    'dock_x': geo['dock_x'],
                    'dock_y': geo['dock_y'],
                }

        slot_summary = ' '.join(
            f'{sk}={slots_pub[sk]["station"]}' for sk in ('L1', 'L2', 'L3', 'R1', 'R2', 'R3')
        )
        payload = {
            'seed': self.station_layout.get('seed'),
            'scouting_complete': bool(self.rf_plan_built),
            'discovered_count': len(self.discovered_slots),
            'total_slots': 6,
            'slots': slots_pub,
            'stations': revealed_stations,
            'summary': f'Keşif ({len(self.discovered_slots)}/6): {slot_summary}',
        }
        self.pub_layout.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _publish_rf_decision(self):
        station_status = {}
        for sk in ('L1', 'L2', 'L3', 'R1', 'R2', 'R3'):
            disc = self.discovered_slots.get(sk)
            if disc is None:
                station_status[sk] = 'GİZLİ (?)'
            else:
                st = disc['station']
                if disc['role'] == 'pickup':
                    if st in self.picked_stations:
                        station_status[f'{sk}:{st}'] = 'ALINDI'
                    elif st in self.rf_matched_pairs:
                        station_status[f'{sk}:{st}'] = f'EŞLEŞTİ->{self.rf_matched_pairs[st]["target"]}'
                    else:
                        station_status[f'{sk}:{st}'] = 'KEŞFEDİLDİ'
                else:
                    if st in self.delivered_stations:
                        station_status[f'{sk}:{st}'] = 'DOLU (TESLİM)'
                    elif any(m.get('target') == st for m in self.rf_matched_pairs.values()):
                        station_status[f'{sk}:{st}'] = 'EŞLEŞTİ (BOŞ)'
                    else:
                        station_status[f'{sk}:{st}'] = 'KEŞFEDİLDİ (BOŞ)'

        payload = {
            'mode': 'blind_rf_scout_and_match',
            'scouting_complete': bool(self.rf_plan_built),
            'discovered_count': len(self.discovered_slots),
            'latest': dict(self.latest_rf_decision),
            'rf_targets': dict(self.rf_target_by_station),
            'matched_pairs': dict(self.rf_matched_pairs),
            'scanned_count': len(self.scanned_rf_records),
            'station_status': station_status,
            'picked': sorted(list(self.picked_stations)),
            'delivered': sorted(list(self.delivered_stations)),
            'history': list(self.rf_decision_history[-14:]),
        }
        self.pub_rf_decision.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _record_rf_decision(self, tag_id: str, source_station: str, role: str, resolved_target: str, reason: str, match_code: str = '', cargo_code: str = ''):
        entry = {
            'tag_id': str(tag_id or '-'),
            'source_station': str(source_station or '-'),
            'role': str(role or '-'),
            'resolved_target': str(resolved_target or '-'),
            'match_code': str(match_code or '-'),
            'cargo_code': str(cargo_code or '-'),
            'reason': str(reason or ''),
            'timestamp': time.strftime('%H:%M:%S'),
        }
        self.latest_rf_decision = entry
        self.rf_decision_history.append(entry)
        if len(self.rf_decision_history) > 25:
            self.rf_decision_history = self.rf_decision_history[-25:]
        self.get_logger().info(
            f'[DİNAMİK RF EŞLEŞTİRME] Tag={entry["tag_id"]} | İstasyon={entry["source_station"]} ({entry["role"]}) '
            f'-> Hedef={entry["resolved_target"]} | Kod={entry["match_code"]} | {entry["reason"]}'
        )
        self._publish_rf_decision()

    def _normalize_mission_steps(self, raw_steps):
        """YAML/JSON görev adımlarını doğrular; şartname dışı START_PICK adımlarını eler, RF_TARGET desteğini korur."""
        normalized = []
        for raw in (raw_steps or []):
            if not isinstance(raw, dict):
                continue
            if raw.get('enabled', True) is False:
                continue
            st = str(raw.get('station', '')).strip()
            if st == 'START_PICK':
                self.get_logger().warn('Şartname dışı START_PICK adımı atlandı (ilk alım A istasyonundan yapılır).')
                continue
            if st not in ('RF_TARGET', 'PLAN_RF') and st not in self.nodes:
                self.get_logger().warn(f'Geçersiz istasyon adımı atlandı: {raw}')
                continue
            normalized.append(dict(raw))
        return normalized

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
                steps = self._normalize_mission_steps(data.get('steps', []))
                if steps:
                    self.mission_steps = steps
                    return
            except Exception as exc:
                self.get_logger().warn(f'Görev konfigürasyonu okunamadı ({cfg_path}): {exc}')

        self.mission_steps = [
            {'stage': 1, 'label': 'Keşif 1/6: Sol Slot L1 RF Taraması [?]', 'action': 'scan', 'station': 'SCAN_L1', 'slot': 'L1'},
            {'stage': 1, 'label': 'Keşif 2/6: Sol Slot L2 RF Taraması [?]', 'action': 'scan', 'station': 'SCAN_L2', 'slot': 'L2'},
            {'stage': 1, 'label': 'Keşif 3/6: Sol Slot L3 RF Taraması [?]', 'action': 'scan', 'station': 'SCAN_L3', 'slot': 'L3'},
            {'stage': 2, 'label': 'Keşif 4/6: Sağ Slot R1 RF Taraması [?]', 'action': 'scan', 'station': 'SCAN_R1', 'slot': 'R1'},
            {'stage': 2, 'label': 'Keşif 5/6: Sağ Slot R2 RF Taraması [?]', 'action': 'scan', 'station': 'SCAN_R2', 'slot': 'R2'},
            {'stage': 2, 'label': 'Keşif 6/6: Sağ Slot R3 RF Taraması [?]', 'action': 'scan', 'station': 'SCAN_R3', 'slot': 'R3'},
            {'stage': 3, 'label': 'Dinamik RF Eşleştirme ve Dağıtım Rotası Planlama', 'action': 'plan_rf_missions', 'station': 'PLAN_RF'},
        ]

    def set_sequence_cb(self, msg: String):
        """Dışarıdan JSON ile yeni istasyon görev sırası yükleme."""
        try:
            data = json.loads(msg.data)
            steps = data.get('steps', data) if isinstance(data, dict) else data
            if isinstance(steps, list) and steps:
                norm = self._normalize_mission_steps(steps)
                if norm:
                    self.mission_steps = norm
                    self.step_index = 0
                    self.get_logger().info(f'Yeni görev sırası yüklendi ({len(norm)} adım).')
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
        self.line_alignment_breakout_active = False
        self._reset_loop_tracker()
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
        first_loc = not self.loc_odom_received
        self.loc_odom_received = True
        self.odom_received = True
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.robot_yaw = normalize_angle(euler_from_quaternion(q.x, q.y, q.z, q.w))
        if first_loc and self.phase == 'IDLE' and math.hypot(self.robot_x - self.spawn_x, self.robot_y - self.spawn_y) > 0.80:
            nearest = min(
                self.nodes.items(),
                key=lambda kv: math.hypot(kv[1][0] - self.robot_x, kv[1][1] - self.robot_y),
            )[0]
            self.current_node = nearest
            self.segment_start_xy = (self.robot_x, self.robot_y)
            self.get_logger().info(
                f'Başlangıç konumu START dışında ({self.robot_x:.2f}, {self.robot_y:.2f}); '
                f'en yakın düğüm seçildi: {self.current_node}.'
            )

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

        if self.publish_map_odom_tf:
            now_tf = time.monotonic()
            if (now_tf - self._slam_check_mono) >= 2.0:
                self._slam_check_mono = now_tf
                self._slam_toolbox_active = ('slam_toolbox' in self.get_node_names())
            if not self._slam_toolbox_active:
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
        st_name = str(msg.active_node or '').strip()
        if st_name:
            self.station_rfid_seen[st_name] = msg.tag_id

        # RF verisi: role:slot|match_code|cargo_code|P<prio> (ör. pickup:L2|KOD-866|YUK-A-41|P1)
        task_str = str(msg.active_task or '').strip()
        if ':' in task_str:
            role, rest = [p.strip() for p in task_str.split(':', 1)]
            parts = [p.strip() for p in rest.split('|')]
            slot_or_tgt = parts[0] if len(parts) > 0 else ''
            match_code = parts[1] if len(parts) > 1 else ''
            cargo_code = parts[2] if len(parts) > 2 else ''
            prio_str = parts[3] if len(parts) > 3 else 'P1'
            try:
                priority = int(prio_str.lstrip('Pp') or '1')
            except Exception:
                priority = 1

            self.scanned_rf_records[st_name or msg.tag_id] = {
                'tag_id': msg.tag_id,
                'station': st_name,
                'slot': slot_or_tgt,
                'role': role,
                'match_code': match_code,
                'cargo_code': cargo_code,
                'priority': priority,
                'timestamp': time.strftime('%H:%M:%S'),
            }

            if role == 'dispatch' and st_name == 'START':
                self._record_rf_decision(
                    msg.tag_id, 'START', 'dispatch', 'L1-L3 -> R1-R3',
                    'Başlangıç RF okundu: A-F harfleri gizli (?); araç boşken alım ve teslim slotlarını tarayacak.'
                )
            elif role in ('pickup', 'dropoff') and slot_or_tgt in self.SLOT_GEOMETRY:
                self._register_discovered_slot(slot_or_tgt, st_name, role, msg.tag_id, match_code, cargo_code, priority)

    def rfid_history_cb(self, msg: String):
        """Yalnızca fiilen okunmuş (scanned) RFID geçmişinden keşfedilen slotları senkronize eder."""
        try:
            data = json.loads(msg.data)
            for item in (data.get('tags') or []):
                st = str(item.get('station', '')).strip()
                slot = str(item.get('slot', '')).strip()
                role = str(item.get('role', '')).strip()
                mcode = str(item.get('match_code', '')).strip()
                ccode = str(item.get('cargo_code', '')).strip()
                prio = int(item.get('priority', 1) or 1)
                if slot in self.SLOT_GEOMETRY and st and role in ('pickup', 'dropoff') and slot not in self.discovered_slots:
                    self._register_discovered_slot(slot, st, role, str(item.get('tag_id', '')), mcode, ccode, prio)
        except Exception:
            pass

    def line_cb(self, msg: Vector3):
        self.line_lat_err = msg.x
        self.line_yaw_err = msg.y
        self.line_valid = (msg.z > 0.5)

    def obstacle_cb(self, msg: Bool):
        self.raw_obstacle_stop = bool(msg.data)
        if self.latest_obstacle_info is None:
            self.obstacle_detected = self.raw_obstacle_stop

    def obstacle_slow_cb(self, msg: Bool):
        self.obstacle_slow = bool(msg.data)

    def speed_scale_cb(self, msg: Float32):
        self.raw_speed_scale = max(0.0, min(1.0, float(msg.data)))

    def obstacle_dist_cb(self, msg: Float32):
        self.min_obstacle_dist = float(msg.data)

    def side_clear_cb(self, msg: Vector3):
        self.side_left_clear = float(msg.x)
        self.side_right_clear = float(msg.y)

    def obstacle_info_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.latest_obstacle_info = data
            self.latest_obstacle_info_time = time.monotonic()
            self.side_left_clear = float(data.get('left_clear', self.side_left_clear))
            self.side_right_clear = float(data.get('right_clear', self.side_right_clear))
            self.front_left_clear = float(data.get('front_left_clear', self.front_left_clear))
            self.front_right_clear = float(data.get('front_right_clear', self.front_right_clear))
            self.rear_clear = float(data.get('rear_clear', self.rear_clear))
        except Exception:
            pass

    def active_obstacles_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            items = data.get('obstacles', data) if isinstance(data, dict) else data
            updated = {}
            if isinstance(items, list):
                for item in items:
                    if not isinstance(item, dict) or not item.get('active', True):
                        continue
                    oid = str(item.get('id') or item.get('model_name') or '')
                    if not oid:
                        continue
                    updated[oid] = dict(item)
            self.active_obstacles = updated
        except Exception:
            pass

    def _set_front_camera_enabled(self, enable: bool, reason: str = ''):
        if enable and self.sub_front_cam is None:
            self.sub_front_cam = self.create_subscription(
                Image, '/front_camera/image_raw', self.front_cam_cb, 5
            )
            self.get_logger().info(f'Ön kamera açıldı ({reason}).')
        elif (not enable) and self.sub_front_cam is not None:
            try:
                self.destroy_subscription(self.sub_front_cam)
            except Exception:
                pass
            self.sub_front_cam = None
            self.latest_front_bgr = None
            self.get_logger().info(f'Ön kamera kapatıldı ({reason}).')

    def _set_rear_camera_enabled(self, enable: bool, reason: str = ''):
        if enable and self.sub_rear_cam is None:
            self.sub_rear_cam = self.create_subscription(
                Image, '/rear_camera/image_raw', self.rear_cam_cb, 5
            )
            self.get_logger().info(f'Arka/çatal kamerası açıldı ({reason}).')
        elif (not enable) and self.sub_rear_cam is not None:
            try:
                self.destroy_subscription(self.sub_rear_cam)
            except Exception:
                pass
            self.sub_rear_cam = None
            self.latest_rear_bgr = None
            self.get_logger().info(f'Arka/çatal kamerası kapatıldı ({reason}).')

    def _append_video_log(self, event: str, extra: dict = None):
        try:
            os.makedirs(self.video_record_dir, exist_ok=True)
            log_path = os.path.join(self.video_record_dir, 'task_video_log.jsonl')
            rec = {
                'event': event,
                'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
                'x': round(self.robot_x, 3),
                'y': round(self.robot_y, 3),
                'phase': self.phase,
                'stage': self.video_stage,
                'station': self.video_station,
                'camera_layout': 'split_front_rear',
                'video_file': self.video_filepath,
                'frames': self.video_frame_count,
            }
            if extra:
                rec.update(extra)
            with open(log_path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        except Exception:
            pass

    def _start_task_video_recording(self, stage: str, station: str):
        os.makedirs(self.video_record_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        safe_st = ''.join(ch if ch.isalnum() or ch in ('_', '-') else '_' for ch in str(station or 'ST'))
        self.video_filepath = os.path.join(self.video_record_dir, f'task_{stamp}_{safe_st}_{stage}.mp4')
        self.video_writer = None  # İlk kamera karesinde bölünmüş ekran (1280x480) ile açılır
        self.video_recording_active = True
        self.video_stage = stage
        self.video_station = station
        self.video_frame_count = 0
        self.video_start_mono = time.monotonic()
        self.video_last_log_mono = self.video_start_mono
        self.video_last_frame_mono = 0.0
        self._append_video_log('START')
        self.get_logger().info(
            f'Bölünmüş ekran (Ön+Arka) görev video kaydı başlatıldı [{time.strftime("%H:%M:%S")}] | '
            f'Konum: ({self.robot_x:.2f}, {self.robot_y:.2f}) m | '
            f'Aşama: {stage} ({station}) -> {self.video_filepath}'
        )

    def _stop_task_video_recording(self):
        if not self.video_recording_active:
            return
        dur = max(0.0, time.monotonic() - self.video_start_mono)
        if self.video_writer is not None:
            try:
                self.video_writer.release()
            except Exception:
                pass
            self.video_writer = None
        self._append_video_log('STOP', {'duration_sec': round(dur, 2)})
        self.get_logger().info(
            f'Görev video kaydı durduruldu [{time.strftime("%H:%M:%S")}] | '
            f'Konum: ({self.robot_x:.2f}, {self.robot_y:.2f}) m | '
            f'Aşama: {self.video_stage} ({self.video_station}) | '
            f'Kare: {self.video_frame_count} ({dur:.1f} sn) -> {self.video_filepath}'
        )
        self.video_recording_active = False
        self.video_stage = ''
        self.video_station = ''
        self.video_filepath = ''
        self.video_frame_count = 0

    def _is_docking_approach_now(self) -> bool:
        if not self.active_route or self.route_index >= len(self.active_route):
            return False
        target_name = self.active_route[self.route_index]
        prev_name = self.active_route[self.route_index - 1] if self.route_index > 0 else self.current_node
        is_rev_seg = (prev_name, target_name) in self.reverse_dock_segments

        if self.phase == 'ADV_MOVING':
            action = str((self.active_step or {}).get('action', 'visit'))
            if action not in ('pickup', 'dropoff'):
                return False
            if is_rev_seg:
                return True
            if self.route_index == len(self.active_route) - 1 and target_name in self.nodes:
                tx, ty, _ = self.nodes[target_name]
                return math.hypot(tx - self.robot_x, ty - self.robot_y) <= 2.20
            return False

        if self.phase in ('GO_TO_PICKUP', 'GO_TO_DROPOFF'):
            if is_rev_seg:
                return True
            if self.route_index == len(self.active_route) - 1 and target_name in self.nodes:
                tx, ty, _ = self.nodes[target_name]
                return math.hypot(tx - self.robot_x, ty - self.robot_y) <= 2.20
            return False

        return False

    def _current_video_stage_and_station(self):
        if self.phase in ('ADV_PICKING_UP', 'PICKING_UP'):
            st = str((self.active_step or {}).get('station', self.pickup_target or self.current_node))
            return 'YUK_ALMA', st
        if self.phase in ('ADV_DROPPING_OFF', 'DROPPING_OFF'):
            st = str((self.active_step or {}).get('station', self.dropoff_target or self.current_node))
            return 'YUK_BIRAKMA', st
        if self.phase == 'ADV_MOVING':
            act = str((self.active_step or {}).get('action', ''))
            st = str((self.active_step or {}).get('station', self.current_node))
            return ('YANASMA_ALMA' if act == 'pickup' else 'YANASMA_BIRAKMA'), st
        if self.phase == 'GO_TO_PICKUP':
            return 'YANASMA_ALMA', (self.pickup_target or self.current_node)
        if self.phase == 'GO_TO_DROPOFF':
            return 'YANASMA_BIRAKMA', (self.dropoff_target or self.current_node)
        return 'ISLEM', self.current_node

    def _update_camera_and_video_lifecycle(self):
        """Kamera ve video kaydını yalnızca yanaşma, yük alma, yük bırakma (ve kısa Engel Bildirimi karesi) için açık tutar."""
        in_inactive_mode = (self.emergency_stop_active or self.manual_switch_active)
        dock_approach = (not in_inactive_mode) and self._is_docking_approach_now()
        want_task_video = (not in_inactive_mode) and should_record_task_video(
            self.phase, is_docking_approach=dock_approach
        )
        want_obs_cam = (
            (not in_inactive_mode)
            and (self.obstacle_wait_sec >= max(0.35, self.snapshot_delay_sec - 0.85))
            and (not self.snapshot_sent_for_stop)
        )

        if want_task_video != self.task_cam_gate_active:
            self.task_cam_gate_active = want_task_video
            self.pub_cam_gate.publish(Bool(data=want_task_video))

        if want_task_video:
            stage, station = self._current_video_stage_and_station()
            if not self.video_recording_active:
                self._start_task_video_recording(stage, station)
            elif self.video_station != station:
                self._stop_task_video_recording()
                self._start_task_video_recording(stage, station)
            elif self.video_stage != stage:
                self.video_stage = stage
                self._append_video_log('STAGE_CHANGE')
                self.get_logger().info(
                    f'Kayıt aşaması güncellendi [{time.strftime("%H:%M:%S")}] | '
                    f'Konum: ({self.robot_x:.2f}, {self.robot_y:.2f}) m | Aşama: {stage} ({station})'
                )
        elif self.video_recording_active:
            self._stop_task_video_recording()

        need_front_cam = want_task_video or want_obs_cam
        if need_front_cam:
            reason = f'{self.video_stage}:{self.video_station}' if want_task_video else 'Engel Bildirimi'
            self._set_front_camera_enabled(True, reason=reason)
        else:
            self._set_front_camera_enabled(False, reason='aşama dışı / işlem tamamlandı')

        if want_task_video:
            self._set_rear_camera_enabled(True, reason=f'{self.video_stage}:{self.video_station}')
        else:
            self._set_rear_camera_enabled(False, reason='aşama dışı / işlem tamamlandı')

    def _write_split_task_video_frame(self):
        if not self.video_recording_active:
            return
        now_m = time.monotonic()
        # İlk karede her iki kameranın da hazır olması için en fazla 0.30 sn bekle (tek kamera yedek korumalı)
        if (
            self.video_frame_count == 0
            and (self.latest_front_bgr is None or self.latest_rear_bgr is None)
            and (now_m - self.video_start_mono) < 0.30
        ):
            return
        if self.latest_front_bgr is None and self.latest_rear_bgr is None:
            return
        if self.video_last_frame_mono > 0.0 and (now_m - self.video_last_frame_mono) < 0.055:
            return

        try:
            now_str = time.strftime('%Y-%m-%d %H:%M:%S')
            cam_mode = 'ON+ARKA' if (self.latest_front_bgr is not None and self.latest_rear_bgr is not None) else 'TEK KAMERA YEDEK'
            overlay = (
                f'{now_str} | X:{self.robot_x:.2f} Y:{self.robot_y:.2f} m | '
                f'{self.video_stage} [{self.video_station}] | {cam_mode}'
            )
            stamped = compose_split_camera_frame(
                self.latest_front_bgr, self.latest_rear_bgr, overlay, pane_w=640, pane_h=480
            )
            h, w = stamped.shape[:2]

            if self.video_writer is None:
                # Tarayıcı HTML5 <video> uyumu için önce H.264 (avc1), olmazsa mp4v/MJPG kullan
                writer = None
                for fourcc_name, ext in (('avc1', '.mp4'), ('mp4v', '.mp4'), ('MJPG', '.avi')):
                    cand_path = os.path.splitext(self.video_filepath)[0] + ext
                    cand = cv2.VideoWriter(
                        cand_path,
                        cv2.VideoWriter_fourcc(*fourcc_name),
                        15.0,
                        (w, h),
                    )
                    if cand.isOpened():
                        self.video_filepath = cand_path
                        writer = cand
                        break
                    cand.release()
                if writer is not None:
                    self.video_writer = writer

            if self.video_writer is not None:
                self.video_writer.write(stamped)
                self.video_frame_count += 1
                self.video_last_frame_mono = now_m

            if (now_m - self.video_last_log_mono) >= 1.0:
                self.video_last_log_mono = now_m
                self._append_video_log('FRAME_TICK')
        except Exception:
            pass

    def front_cam_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.latest_front_bgr = frame
        except Exception:
            return
        self._write_split_task_video_frame()

    def rear_cam_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.latest_rear_bgr = frame
        except Exception:
            return
        self._write_split_task_video_frame()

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
            self.picked_stations.clear()
            self.delivered_stations.clear()
            self.rf_matched_pairs.clear()
            self.rf_target_by_station.clear()
            self.scanned_rf_records.clear()
            self.discovered_slots.clear()
            self.dropoff_zone_rules.clear()
            self.rf_plan_built = False
            self.idle_since_mono = None
            self.idle_charge_triggered = False
            self.charging_completed = False
            self.going_to_charger = False
            self.charge_status_text = 'Normal'
            self._build_topology_from_layout(self.station_layout)
            self._publish_station_layout()
            self._publish_rf_decision()
            if self.mission_mode == 'advanced_abcd':
                self._load_advanced_mission_config()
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
        """Boş/yüklü, bırakma geri çekilme ve çatal yüksekliği bağlamına uygun sönümlü hız rampası."""
        now_m = time.monotonic()
        gentle = (now_m < self.resume_ramp_until)
        retreating = (now_m < self.dropoff_retreat_until)
        fork_ctx = self.get_fork_load_context()
        if retreating:
            acc_v = 0.28
            acc_w = 0.55
        elif fork_ctx['is_loaded']:
            acc_v = 0.40 if gentle else 0.72
            acc_w = 0.90 if gentle else 1.65
        elif fork_ctx['fork_raised']:
            acc_v = 0.55 if gentle else 0.90
            acc_w = 1.25 if gentle else 1.95
        else:
            acc_v = 0.65 if gentle else 1.15
            acc_w = 1.45 if gentle else 2.35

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
        self.resume_ramp_until = time.monotonic() + 0.9

    def obstacle_cleared_cb(self, msg: String):
        """Yalnızca kaldırılan ilgili engeli listeden düşer; başka aktif engel yolu kapatıyorsa ona dokunmaz."""
        ox, oy = None, None
        obs_id = ''
        remaining_count = 0
        remaining_obs = None
        try:
            payload = json.loads(msg.data)
            ox = payload.get('x')
            oy = payload.get('y')
            obs_id = str(payload.get('obstacle_id') or payload.get('id') or '')
            remaining_count = int(payload.get('remaining_active_count', 0))
            remaining_obs = payload.get('remaining_obstacles')
        except Exception:
            pass

        # Aktif engel sözlüğünden yalnızca ilgili engeli çıkar
        if obs_id and obs_id in self.active_obstacles:
            self.active_obstacles.pop(obs_id, None)
        elif isinstance(remaining_obs, list):
            self.active_obstacles = {
                str(o.get('id') or o.get('model_name')): dict(o)
                for o in remaining_obs
                if isinstance(o, dict) and (o.get('id') or o.get('model_name'))
            }

        fx, fy = None, None
        if ox is not None and oy is not None:
            try:
                fx, fy = float(ox), float(oy)
                self.recent_alert_positions = [
                    (px, py, pt) for (px, py, pt) in self.recent_alert_positions
                    if math.hypot(px - fx, py - fy) > 0.85
                ]
            except Exception:
                fx, fy = None, None

        # Kaldırılan engel şu an bypass edilen veya önümüzdeki engel mi kontrol et
        removed_was_bypass_target = True
        if self.bypass_active and self.bypass_obstacle_xy is not None and fx is not None and fy is not None:
            removed_was_bypass_target = (math.hypot(self.bypass_obstacle_xy[0] - fx, self.bypass_obstacle_xy[1] - fy) <= 1.05)

        removed_was_blocking = True
        if self.current_blocking_xy is not None and fx is not None and fy is not None:
            removed_was_blocking = (math.hypot(self.current_blocking_xy[0] - fx, self.current_blocking_xy[1] - fy) <= 1.05)
        elif fx is not None and fy is not None and remaining_count > 0:
            removed_was_blocking = (math.hypot(self.robot_x - fx, self.robot_y - fy) <= 1.85)

        other_active_still_blocks = False
        if remaining_count > 0 and isinstance(remaining_obs, list):
            c = math.cos(self.robot_yaw)
            s = math.sin(self.robot_yaw)
            for o in remaining_obs:
                try:
                    rx = float(o.get('x')) - self.robot_x
                    ry = float(o.get('y')) - self.robot_y
                    along = rx * c + ry * s
                    lat = abs(-rx * s + ry * c)
                    if 0.0 <= along <= (self.obs_stop_dist + 0.50) and lat <= (self.corridor_half_width + 0.20):
                        other_active_still_blocks = True
                        break
                except Exception:
                    continue

        was_bypass = self.bypass_active
        was_waiting = (self.obstacle_wait_sec > 0.0 or self.warning_sound_active or self.obstacle_detected)

        if was_bypass and (removed_was_bypass_target or remaining_count == 0):
            self.bypass_active = False
            self.bypass_waypoints = []
            self.bypass_index = 0
            self.bypass_obstacle_xy = None
            self.bypass_cooldown_until = time.monotonic() + 1.2
            self.obstacle_detected = False
            self.obstacle_slow = False
            self.obstacle_wait_sec = 0.0
            self.last_beep_wait_sec = -10.0
            self.snapshot_sent_for_stop = False
            self.current_blocking_xy = None
            self.publish_warning_sound(False)
            self.rejoin_active_route_forward(allow_skip=True)
            self.publish_ros_path(self.active_route)
            self.get_logger().info(
                f'İlgili engel ({obs_id or "tekil"}) kaldırıldı; dolaşma iptal edilip ana rotadaki ileri düğüme yumuşak bağlanılıyor.'
            )
        elif was_waiting and (removed_was_blocking or remaining_count == 0) and not other_active_still_blocks:
            self.obstacle_detected = False
            self.obstacle_slow = False
            self.obstacle_wait_sec = 0.0
            self.last_beep_wait_sec = -10.0
            self.snapshot_sent_for_stop = False
            self.current_blocking_xy = None
            self.publish_warning_sound(False)
            self.rejoin_active_route_forward(allow_skip=False)
            self.get_logger().info(
                f'İlgili engel ({obs_id or "tekil"}) kaldırıldı; bekleme sayacı ve ikaz sıfırlandı, rotaya yumuşak devam ediliyor.'
            )
        else:
            self.get_logger().info(
                f'Engel ({obs_id or "tekil"}) listeden çıkarıldı; diğer aktif engel(ler) ({remaining_count}) için koruma sürüyor.'
            )

    def command_fork_height(self, height_m: float):
        self.target_fork_height = max(0.0, min(0.18, float(height_m)))
        self.update_fork_effort_control()

    def update_fork_effort_control(self, hold_pos=None):
        """75 kg yük kapasiteli, hidrolik E-Stop kilitli ve yumuşak bırakma sönümlü kapalı çevrim PID çatal kontrolü."""
        lowering_loaded = (
            hold_pos is None
            and self.target_fork_height <= 0.005
            and (self.is_loaded or self.phase in ('ADV_DROPPING_OFF', 'DROPPING_OFF'))
        )
        if hold_pos is not None:
            target_pos = max(0.0, min(0.18, float(hold_pos)))
            self.fork_cmd_pos = target_pos
        else:
            target_pos = self.target_fork_height
            # Yüklü indirirken ani düşüş/sıçrama olmaması için kontrollü yumuşak iniş hızı
            max_step = (0.13 if lowering_loaded else 0.28) * self.control_dt
            diff = target_pos - self.fork_cmd_pos
            if abs(diff) <= max_step:
                self.fork_cmd_pos = target_pos
            else:
                self.fork_cmd_pos += math.copysign(max_step, diff)

        if target_pos <= 0.005 and self.fork_pos <= 0.008:
            self.fork_err_int = 0.0
            effort = 0.0
        else:
            err = self.fork_cmd_pos - self.fork_pos
            self.fork_err_int = max(-0.5, min(0.5, self.fork_err_int + err * self.control_dt))
            if lowering_loaded:
                # 75 kg yük zemine temas edene kadar orantılı yerçekimi karşılaması + yüksek sönümleme
                blend = min(1.0, max(0.0, (self.fork_pos - 0.008) / 0.025))
                ff = (10.0 + self.rated_payload_kg) * 9.81 * blend
                kd = 240.0
            elif target_pos <= 0.005:
                ff = 0.0
                kd = 180.0
            elif self.is_loaded or self.phase in ('PICKING_UP', 'ADV_PICKING_UP'):
                ff = (10.0 + self.rated_payload_kg) * 9.81
                kd = 160.0
            else:
                ff = 100.0
                kd = 150.0
            effort = ff + 2400.0 * err + 700.0 * self.fork_err_int - kd * self.fork_vel
            effort = max(-500.0, min(2100.0, effort))

        self.last_fork_effort = float(effort)
        msg = Float64MultiArray()
        msg.data = [self.last_fork_effort]
        self.pub_fork.publish(msg)

    def publish_electrical_telemetry(self):
        """48V LiFePO4 batarya paketi voltaj, akım, güç ve şarj durumu telemetrisi."""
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
        power_w = round(self.pack_voltage_v * abs(self.pack_current_a), 1)

        idle_rem = 0.0
        if self.idle_since_mono is not None and self.phase in ('ALL_COMPLETED', 'COMPLETED') and not self.charging_completed:
            idle_rem = max(0.0, self.idle_to_charger_sec - (time.monotonic() - self.idle_since_mono))

        payload = {
            'voltage_v': self.pack_voltage_v,
            'current_a': round(self.pack_current_a, 2),
            'power_w': power_w,
            'battery_pct': round(self.battery_pct, 1),
            'rated_payload_kg': self.rated_payload_kg,
            'charging': (self.phase == 'CHARGING'),
            'charge_completed': bool(self.charging_completed),
            'going_to_charger': bool(self.going_to_charger),
            'charge_status': self.charge_status_text,
            'idle_to_charger_remaining_sec': round(idle_rem, 1),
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

    def _remaining_route_xy(self):
        if not self.active_route or self.route_index >= len(self.active_route):
            return []
        pts = []
        for n in self.active_route[self.route_index:]:
            if n in self.nodes:
                nx, ny, _ = self.nodes[n]
                pts.append((float(nx), float(ny)))
        return pts

    def _publish_bypass_ros_path(self, bypass_wps):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        pts = [(self.robot_x, self.robot_y)] + list(bypass_wps)
        for wx, wy in pts:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.pub_path.publish(path_msg)

    def publish_obstacle_camera_alert(self):
        """Engel önünde kısa sabit bekleme sonrası ön kamera fotoğrafıyla tekil bildirim üret."""
        if self.current_blocking_xy is not None:
            ox, oy = self.current_blocking_xy
            obs_dist = max(0.18, min(3.0, math.hypot(ox - self.robot_x, oy - self.robot_y) - 0.20))
        else:
            obs_dist = max(0.18, min(3.0, self.min_obstacle_dist))
            ox = self.robot_x + (0.20 + obs_dist) * math.cos(self.robot_yaw)
            oy = self.robot_y + (0.20 + obs_dist) * math.sin(self.robot_yaw)
        now_t = time.monotonic()
        now_hms = time.strftime('%H:%M:%S')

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
                cv2.rectangle(small, (0, 0), (384, 30), (12, 18, 28), -1)
                cv2.putText(
                    small,
                    f'{now_hms} | ENGEL ({ox:.2f},{oy:.2f})m | {obs_dist:.2f}m',
                    (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 220, 255), 2, cv2.LINE_AA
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
            'robot_x': round(self.robot_x, 2),
            'robot_y': round(self.robot_y, 2),
            'distance_m': round(obs_dist, 2),
            'is_loaded': bool(self.is_loaded),
            'active_node': self.current_node,
            'timestamp': now_hms,
            'image_b64': img_b64,
        }
        self.pub_obs_alert.publish(String(data=json.dumps(alert, ensure_ascii=False)))
        self.get_logger().warn(
            f'Engel bildirimi gönderildi (#{self.alert_counter}) [{now_hms}]: '
            f'engel ({ox:.2f}, {oy:.2f}) m, robot ({self.robot_x:.2f}, {self.robot_y:.2f}) m, mesafe {obs_dist:.2f} m.'
        )

    def start_obstacle_bypass(self):
        """15 saniye bekledikten sonra engel gerçekten rota koridorunu kesiyorsa geniş yan koridordan güvenli ara noktalarla dolaş."""
        corridor_eval = self.last_corridor_eval or {}
        if not should_bypass_obstacle(
            corridor_eval.get('path_blocked', True),
            corridor_eval.get('obstacle_behind_goal', False),
        ):
            self.get_logger().info(
                'Engel rota/hedef koridorunu kesmiyor veya hedefin arkasında; bypass açılmadı, temiz rota korunuyor.'
            )
            self.obstacle_wait_sec = 0.0
            self.last_beep_wait_sec = -10.0
            self.snapshot_sent_for_stop = False
            self.publish_warning_sound(False)
            return

        if self.current_blocking_xy is not None:
            obs_x, obs_y = self.current_blocking_xy
        else:
            obs_dist = max(0.25, min(2.5, self.min_obstacle_dist))
            obs_x = self.robot_x + (0.20 + obs_dist) * math.cos(self.robot_yaw)
            obs_y = self.robot_y + (0.20 + obs_dist) * math.sin(self.robot_yaw)

        fork_ctx = self.get_fork_load_context()
        route_rem = self._remaining_route_xy()
        side_name, wps, d_lat = compute_wide_side_bypass(
            robot_x=self.robot_x,
            robot_y=self.robot_y,
            robot_yaw=self.robot_yaw,
            obs_x=obs_x,
            obs_y=obs_y,
            route_xy_remaining=route_rem,
            side_left_clear=self.side_left_clear,
            side_right_clear=self.side_right_clear,
            front_left_clear=self.front_left_clear,
            front_right_clear=self.front_right_clear,
            active_obstacles=list(self.active_obstacles.values()),
            robot_width=2.0 * fork_ctx['half_width_m'],
            fork_tail_overhang=fork_ctx['tail_overhang_m'],
            extra_lat=fork_ctx['bypass_extra_lat'],
            extra_clear=fork_ctx['bypass_extra_clear'],
        )

        evt = {
            'wait_sec': round(self.obstacle_wait_sec, 2),
            'side': side_name,
            'lateral_offset_m': round(d_lat, 2),
            'waypoints': [[round(px, 2), round(py, 2)] for (px, py) in wps],
            'is_loaded': bool(self.is_loaded),
            'start_x': round(self.robot_x, 2),
            'start_y': round(self.robot_y, 2),
            'obstacle_x': round(obs_x, 2),
            'obstacle_y': round(obs_y, 2),
            'timestamp': time.strftime('%H:%M:%S'),
        }
        self.pub_bypass_evt.publish(String(data=json.dumps(evt, ensure_ascii=False)))

        self.bypass_active = True
        self.bypass_waypoints = list(wps)
        self.bypass_index = 0
        self.bypass_obstacle_xy = (obs_x, obs_y)
        self.bypass_seg_start = (self.robot_x, self.robot_y)
        now_m = time.monotonic()
        if self._is_on_line_or_paper_zone(False):
            self.line_alignment_breakout_active = True
            self.line_breakout_until = max(self.line_breakout_until, now_m + 4.5)
            self.stance_mode = 'LINE_OBSTACLE_BREAKOUT'
        self.flexible_stance_until = max(self.flexible_stance_until, now_m + 4.0)
        self._publish_stance_state(fork_ctx)
        self._publish_bypass_ros_path(self.bypass_waypoints)
        self.publish_warning_sound(False)
        self.obstacle_detected = False
        self.obstacle_wait_sec = 0.0
        self.last_beep_wait_sec = -10.0
        self.snapshot_sent_for_stop = False

        self.get_logger().warn(
            f'15 sn bekleme tamamlandı; engelin {side_name} yan koridorundan ({d_lat:.2f} m genişlik, '
            f'{len(wps)} güvenli ara nokta) hedef hattına bağlanılıyor '
            f'({"yüklü" if self.is_loaded else "boş"} mod).'
        )

    def execute_bypass_step(self) -> bool:
        fork_ctx = self.get_fork_load_context()
        if self.bypass_index >= len(self.bypass_waypoints):
            self.stop_robot()
            self.bypass_active = False
            self.bypass_waypoints = []
            self.bypass_obstacle_xy = None
            self.rejoin_active_route_forward(allow_skip=True)
            self.publish_ros_path(self.active_route)
            now_m = time.monotonic()
            self.bypass_cooldown_until = now_m + 2.0
            self.flexible_stance_until = max(self.flexible_stance_until, now_m + 3.0)
            if self.stance_mode == 'NORMAL':
                self.stance_mode = 'FLEX_OFFSET'
            self._publish_stance_state(fork_ctx)
            self.get_logger().info('Engel geniş yan koridordan güvenle aşıldı, hedef hattına yumuşak bağlanıldı.')
            return True

        tx, ty = self.bypass_waypoints[self.bypass_index]
        sx, sy = self.bypass_seg_start
        dx = tx - self.robot_x
        dy = ty - self.robot_y
        dist = math.hypot(dx, dy)
        seg_dx = tx - sx
        seg_dy = ty - sy
        seg_len = math.hypot(seg_dx, seg_dy)
        bypass_along_rem = ((dx * seg_dx + dy * seg_dy) / seg_len) if seg_len > 1e-3 else dist
        if dist <= 0.12 or (dist <= 0.24 and bypass_along_rem < -0.02):
            self.bypass_seg_start = (tx, ty)
            self.bypass_index += 1
            return False

        desired_yaw = math.atan2(dy, dx)
        heading_err = normalize_angle(desired_yaw - self.robot_yaw)
        max_w_eff = min(0.70 if fork_ctx['is_loaded'] else 1.00, fork_ctx['max_w_eff'])
        turn_scale = 0.60 if (not fork_ctx['rear_safe_for_turn']) else 1.0
        hard_d = float((self.latest_obstacle_info or {}).get('hard_stop_dist', self.min_obstacle_dist))
        bypass_stop_d = 0.44 if fork_ctx['is_loaded'] else (0.40 if fork_ctx['fork_raised'] else 0.38)
        bypass_blocked = bool((self.raw_obstacle_stop and self.min_obstacle_dist < bypass_stop_d) or (hard_d <= self.hard_stop_thresh))
        if abs(heading_err) > 0.28:
            hard_blocked = bool(hard_d <= self.hard_stop_thresh)
            self.obstacle_detected = hard_blocked
            if hard_blocked and not self.warning_sound_active:
                self.publish_warning_sound(True)
            elif (not hard_blocked) and self.warning_sound_active:
                self.publish_warning_sound(False)
            target_v = 0.0
            target_w = max(-max_w_eff * turn_scale, min(max_w_eff * turn_scale, 2.3 * heading_err))
        else:
            # 0.18 m ön LiDAR emniyet sınırı ve bypass sırasında yeni engele karşı koruma
            self.obstacle_detected = bypass_blocked
            if bypass_blocked:
                if not self.warning_sound_active:
                    self.publish_warning_sound(True)
                self.stop_robot()
                return False
            elif self.warning_sound_active:
                self.publish_warning_sound(False)
            base_spd = 0.34 if fork_ctx['is_loaded'] else (0.40 if fork_ctx['fork_raised'] else 0.46)
            spd = min(fork_ctx['max_v_eff'], base_spd) * max(0.35, self.raw_speed_scale)
            target_v = min(spd, max(0.10, 0.95 * dist))
            target_w = max(-max_w_eff, min(max_w_eff, 2.3 * heading_err))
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
    # ÇATAL/YÜK BAĞLAMI ("ÇATALI UNUTMA"), ÇİZGİ KİLİDİ KIRICI VE ESNEK DURUŞ
    # =========================================================================
    def get_fork_load_context(self) -> dict:
        """Çatal yüksekliği, yük durumu ve arka çıkıntı payını her hareket/duruş kararına zorunlu bağlar."""
        fork_h = max(0.0, float(self.fork_pos))
        fork_raised = (fork_h > 0.04) or (self.target_fork_height > 0.04)
        loaded = bool(self.is_loaded)
        tail_overhang_m = 1.12 if loaded else 1.05
        half_width_m = 0.36 if loaded else 0.31
        safe_stop_m = self.obs_stop_dist + (0.08 if loaded else (0.04 if fork_raised else 0.0))
        safe_resume_m = safe_stop_m + 0.14
        turn_sweep_radius_m = math.hypot(tail_overhang_m, half_width_m)
        bypass_extra_lat = 0.12 if loaded else (0.06 if fork_raised else 0.0)
        bypass_extra_clear = 0.22 if loaded else (0.10 if fork_raised else 0.0)
        max_v_eff = min(0.62, self.max_v) if loaded else (min(0.68, self.max_v) if fork_raised else self.max_v)
        max_w_eff = min(0.70, self.max_w) if loaded else (min(0.88, self.max_w) if fork_raised else self.max_w)
        rear_safe_for_turn = (self.rear_clear >= (tail_overhang_m * 0.55))
        return {
            'is_loaded': loaded,
            'fork_pos_m': round(fork_h, 4),
            'fork_raised': fork_raised,
            'tail_overhang_m': tail_overhang_m,
            'half_width_m': half_width_m,
            'safe_stop_m': round(safe_stop_m, 3),
            'safe_resume_m': round(safe_resume_m, 3),
            'turn_sweep_radius_m': round(turn_sweep_radius_m, 3),
            'bypass_extra_lat': bypass_extra_lat,
            'bypass_extra_clear': bypass_extra_clear,
            'max_v_eff': max_v_eff,
            'max_w_eff': max_w_eff,
            'rear_clear_m': round(self.rear_clear, 2),
            'rear_safe_for_turn': bool(rear_safe_for_turn),
        }

    def _publish_stance_state(self, fork_ctx=None):
        ctx = fork_ctx or self.get_fork_load_context()
        payload = {
            'stance_mode': self.stance_mode,
            'line_breakout': bool(self.line_alignment_breakout_active),
            'loop_recovery_count': int(self.loop_recovery_count),
            'fork_ctx': ctx,
            'timestamp': time.strftime('%H:%M:%S'),
        }
        self.pub_stance.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _is_on_line_or_paper_zone(self, is_reverse_dock: bool) -> bool:
        """Robotun kağıt/renkli şerit veya istasyon yanaşma/çıkış hattı üzerinde olup olmadığını belirler."""
        if self.line_valid or is_reverse_dock:
            return True
        if self.active_route and self.route_index < len(self.active_route):
            t_name = self.active_route[self.route_index]
            p_name = self.active_route[self.route_index - 1] if self.route_index > 0 else self.current_node
            if (p_name, t_name) in self.reverse_dock_segments or (t_name, p_name) in self.reverse_dock_segments:
                return True
        rx, ry = self.robot_x, self.robot_y
        if 0.90 <= ry <= 2.65 and any(abs(rx - sx) <= 0.38 for sx in (-5.20, -3.60, -2.00)):
            return True
        if 3.60 <= rx <= 5.35 and any(abs(ry - sy) <= 0.38 for sy in (2.20, -1.00, -3.20)):
            return True
        return False

    def _update_line_obstacle_lock_breakout(self, is_reverse_dock: bool, fork_ctx: dict):
        """
        Kağıt/çizgi üstünden geçerken engel çıktığında robotun çizgiye düz hizalanmaya çalışıp
        kilitlenmesini önleyen özel durum bloğu.
        """
        now_m = time.monotonic()
        near_obs = (
            self.obstacle_detected
            or self.last_corridor_eval.get('path_blocked', False)
            or (self.min_obstacle_dist <= max(1.25, fork_ctx['safe_stop_m'] + 0.55))
        )
        on_line_zone = self._is_on_line_or_paper_zone(is_reverse_dock)

        if on_line_zone and near_obs:
            if not self.line_alignment_breakout_active:
                self.line_alignment_breakout_active = True
                self.stance_mode = 'LINE_OBSTACLE_BREAKOUT'
                self.get_logger().warn(
                    f'Çizgi/şerit üstünde engel algılandı; katı düz hizalanma kilidi kırıldı '
                    f'(çatal: {fork_ctx["fork_pos_m"]*100:.1f} cm, yüklü: {fork_ctx["is_loaded"]}, '
                    f'kuyruk payı: {fork_ctx["tail_overhang_m"]:.2f} m).'
                )
                self._publish_stance_state(fork_ctx)
            self.line_breakout_until = max(self.line_breakout_until, now_m + 3.5)
        elif self.line_alignment_breakout_active and (now_m > self.line_breakout_until) and (not near_obs):
            self.line_alignment_breakout_active = False
            if self.stance_mode == 'LINE_OBSTACLE_BREAKOUT':
                self.stance_mode = 'NORMAL'
                self._publish_stance_state(fork_ctx)

    def _reset_loop_tracker(self):
        self.heading_flip_times.clear()
        self.last_heading_err_sign = 0
        self.progress_anchor_xy = (self.robot_x, self.robot_y)
        self.progress_anchor_t = time.monotonic()

    def _check_and_recover_motion_loop(self, heading_err: float, dist_to_target: float, target_name: str, fork_ctx: dict) -> bool:
        """
        Salınım/takılma/chatter tespit ettiğinde katı duruş kalıbından çıkıp esnek (açılı/ofset)
        duruş ile takılmadan toparlanmayı sağlar. True dönerse bu adımda hedefe esnek varış kabul edilir.
        """
        now_m = time.monotonic()

        # Yönelim hatası işaret çevirme (180° ping-pong) tespiti
        if abs(heading_err) > math.radians(40.0):
            sgn = 1 if heading_err > 0.0 else -1
            if self.last_heading_err_sign != 0 and sgn != self.last_heading_err_sign:
                self.heading_flip_times.append(now_m)
            self.last_heading_err_sign = sgn
        self.heading_flip_times = [t for t in self.heading_flip_times if (now_m - t) <= 4.0]

        # İlerleme tespiti
        moved = math.hypot(self.robot_x - self.progress_anchor_xy[0], self.robot_y - self.progress_anchor_xy[1])
        if moved >= 0.09:
            self.progress_anchor_xy = (self.robot_x, self.robot_y)
            self.progress_anchor_t = now_m

        chatter = bool((self.latest_obstacle_info or {}).get('chatter_detected', False))
        heading_loop = (len(self.heading_flip_times) >= 3)
        stalled = ((now_m - self.progress_anchor_t) >= 4.5) and (dist_to_target > self.pos_tol)

        if not (heading_loop or stalled or chatter):
            if self.stance_mode in ('FLEX_OFFSET', 'SAFE_ANGLED_HOLD') and now_m > self.flexible_stance_until:
                self.stance_mode = 'NORMAL'
            return False

        self.loop_recovery_count += 1
        self.stop_robot()
        self.line_alignment_breakout_active = True
        self.line_breakout_until = now_m + 5.0
        self.flexible_stance_until = now_m + 5.0
        self.segment_start_xy = (self.robot_x, self.robot_y)
        self.resume_ramp_until = now_m + 1.4
        self._reset_loop_tracker()

        reason = 'yönelim salınımı' if heading_loop else ('LiDAR chatter' if chatter else 'ilerleme durması')
        is_precision_dock = (
            self.phase == 'ADV_MOVING'
            and str((self.active_step or {}).get('action', 'visit')) in ('pickup', 'dropoff')
            and self.route_index == len(self.active_route) - 1
        ) or (
            self.phase in ('GO_TO_PICKUP', 'GO_TO_DROPOFF')
            and self.route_index == len(self.active_route) - 1
        )

        # Ara düğüm / kapı düğümü (q5/q6) / ziyaret yakınında kilitlendiyse açılı/ofset duruşla geçişi kabul et
        if (not is_precision_dock) and dist_to_target <= 0.24:
            self.stance_mode = 'FLEX_OFFSET'
            self.get_logger().warn(
                f'Takılma/loop kırıldı ({reason}, #{self.loop_recovery_count}): '
                f'{target_name} düğümüne esnek/ofset duruşla ({dist_to_target*100:.1f} cm) geçiş onaylandı '
                f'(çatal: {fork_ctx["fork_pos_m"]*100:.1f} cm, yüklü: {fork_ctx["is_loaded"]}).'
            )
            self._publish_stance_state(fork_ctx)
            return True

        # Dar alan / arka çatal engeli varsa açılı güvenli duruşa geç
        if not fork_ctx['rear_safe_for_turn']:
            self.stance_mode = 'SAFE_ANGLED_HOLD'
        else:
            self.stance_mode = 'FLEX_OFFSET'

        self.get_logger().warn(
            f'Takılma/loop kırıldı ({reason}, #{self.loop_recovery_count}): '
            f'duruş modu={self.stance_mode}, hedef={target_name} ({dist_to_target:.2f} m), '
            f'çatal={fork_ctx["fork_pos_m"]*100:.1f} cm, arka boşluk={fork_ctx["rear_clear_m"]:.2f} m.'
        )
        self._publish_stance_state(fork_ctx)
        return False

    # =========================================================================
    # ROTA VE ÇİZGİ TAKİP KONTROLCÜSÜ
    # =========================================================================
    def execute_route_step(self) -> bool:
        if not self.active_route or self.route_index >= len(self.active_route):
            self.stop_robot()
            return True

        fork_ctx = self.get_fork_load_context()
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

        # Çizgi üstünde engel çıkarsa düz hizalanma kilidini kır
        self._update_line_obstacle_lock_breakout(is_reverse_dock, fork_ctx)
        flex_active = (
            self.line_alignment_breakout_active
            or (time.monotonic() < self.flexible_stance_until)
            or self.stance_mode in ('LINE_OBSTACLE_BREAKOUT', 'FLEX_OFFSET', 'SAFE_ANGLED_HOLD')
        )

        # Hedef aşıldıysa (along_rem <= 0.04) veya esnek duruş aktifse seg_angle yerine doğrudan hedefe yönel
        use_seg_align = (
            (not flex_active)
            and (dist_to_target < 0.20)
            and (along_rem > 0.04)
            and (seg_len > 1e-3)
        )
        path_angle = seg_angle if use_seg_align else math.atan2(dy, dx)
        desired_yaw = normalize_angle(path_angle + math.pi) if is_reverse_dock else path_angle
        heading_err = normalize_angle(desired_yaw - self.robot_yaw)
        self.goal_yaw_error_deg = float(abs(math.degrees(heading_err)))

        # Salınım / kilitlenme tespiti ve esnek toparlanma
        flex_accept = self._check_and_recover_motion_loop(heading_err, dist_to_target, target_name, fork_ctx)

        is_final_wp = (self.route_index == len(self.active_route) - 1)
        is_door_node = target_name in ('q5', 'q6')
        is_precision_dock = (
            self.phase == 'ADV_MOVING'
            and str((self.active_step or {}).get('action', 'visit')) in ('pickup', 'dropoff')
            and is_final_wp
        ) or (self.phase in ('GO_TO_PICKUP', 'GO_TO_DROPOFF') and is_final_wp)

        # Bypass sonrası veya momentum kaynaklı hedef aşımı (along_rem < 0) salınım koruması
        overshoot_passed = False
        if (not is_final_wp) and (not is_door_node) and (not is_reverse_dock) and (along_rem < -0.02) and (dist_to_target <= 0.45):
            overshoot_passed = True
        elif (not is_precision_dock) and (not is_door_node) and (along_rem < -0.01) and (dist_to_target <= (0.28 if flex_active else 0.14)):
            overshoot_passed = True
        elif is_precision_dock and (along_rem < 0.0) and (dist_to_target <= 0.065):
            overshoot_passed = True

        is_dropoff_dock = is_reverse_dock and (
            self.is_loaded
            or (self.phase == 'ADV_MOVING' and str((self.active_step or {}).get('action', '')) == 'dropoff')
            or self.phase == 'GO_TO_DROPOFF'
        )
        in_dropoff_retreat = (time.monotonic() < self.dropoff_retreat_until) and (not is_reverse_dock)

        reached_xy = flex_accept or overshoot_passed or (dist_to_target <= self.pos_tol) or (
            dist_to_target <= 0.06 and along_rem <= 0.01
        )
        if reached_xy:
            if is_final_wp:
                yaw_err = normalize_angle(tyaw - self.robot_yaw)
                self.goal_yaw_error_deg = float(abs(math.degrees(yaw_err)))
                # Esnek ofset duruşta kapı/ziyaret/RF tarama düğümlerinde katı düz açı kilidini esnet (yük alma/bırakmada hassas hizalama korunur)
                is_scan_step = (
                    self.phase == 'ADV_MOVING'
                    and str((self.active_step or {}).get('action', '')) == 'scan'
                )
                eff_yaw_tol = self.yaw_tol_rad if is_precision_dock else (
                    math.radians(32.0) if is_scan_step else (
                        math.radians(22.0) if (flex_active or flex_accept or overshoot_passed) else self.yaw_tol_rad
                    )
                )
                if abs(yaw_err) > eff_yaw_tol:
                    if is_dropoff_dock:
                        # Bırakma son hizasında küçük kazanç + açısal sönümleme ile salınımı bastır
                        rot_lim = min(0.28, fork_ctx['max_w_eff'])
                        damped_w = 1.15 * yaw_err - 0.25 * self.angular_speed
                        self.publish_ramped_cmd(0.0, max(-rot_lim, min(rot_lim, damped_w)))
                    else:
                        rot_lim = min(0.75, fork_ctx['max_w_eff'])
                        self.publish_ramped_cmd(0.0, max(-rot_lim, min(rot_lim, 2.2 * yaw_err)))
                    return False

            self.current_node = target_name
            self.segment_start_xy = (tx, ty)
            self.route_index += 1
            self._reset_loop_tracker()
            if self.route_index >= len(self.active_route):
                self.stop_robot()
                return True
            return False

        max_w_eff = fork_ctx['max_w_eff']
        max_v_eff = fork_ctx['max_v_eff']
        if is_reverse_dock:
            slow_scale = 1.0
        else:
            slow_scale = max(0.18, min(1.0, self.corridor_speed_scale))
            if self.obstacle_slow and self.latest_obstacle_info is None:
                slow_scale = min(slow_scale, max(0.22, self.raw_speed_scale))

        # Esnek duruşta daha yumuşak açılı harekete izin ver; çatal arka çıkıntısını koru
        if self.stance_mode == 'SAFE_ANGLED_HOLD' and (not fork_ctx['rear_safe_for_turn']) and (not is_reverse_dock):
            turn_in_place_thresh = 0.85 if slow_scale >= 0.40 else 0.45
        else:
            turn_in_place_thresh = 0.55 if flex_active else (0.65 if dist_to_target < 0.15 else 0.25)
        if abs(heading_err) > turn_in_place_thresh:
            # Arka çatal boşluğu dar ve yüklü/çatal yukarıdaysa dönüş hızını düşür
            turn_scale = 0.60 if (not fork_ctx['rear_safe_for_turn']) else 1.0
            if is_dropoff_dock:
                rot_cap = min(0.36, max_w_eff * turn_scale)
                w_cmd = 1.35 * heading_err - 0.25 * self.angular_speed
            else:
                rot_cap = max_w_eff * turn_scale
                w_cmd = 2.4 * heading_err
            target_v = 0.0
            target_w = max(-rot_cap, min(rot_cap, w_cmd))
            self.publish_ramped_cmd(target_v, target_w)
            return False

        if is_reverse_dock:
            if is_dropoff_dock:
                # Yük bırakma yanaşmasında kademeli hız düşürme + düşük kazanç + açısal sönümleme (anti-oscillation)
                if dist_to_target > 0.65:
                    speed = min(0.24, self.dock_v)
                elif dist_to_target > 0.25:
                    ratio = (dist_to_target - 0.25) / 0.40
                    speed = 0.11 + 0.13 * ratio
                else:
                    speed = max(0.045, 0.42 * dist_to_target)
                target_v = -speed
                vision_corr = (
                    (0.32 * self.line_lat_err + 0.18 * self.line_yaw_err)
                    if (self.line_valid and not self.line_alignment_breakout_active)
                    else 0.0
                )
                cte_gain = 0.30 if flex_active else 0.65
                ang = 1.35 * heading_err - cte_gain * cte + vision_corr - 0.28 * self.angular_speed
                w_lim = min(0.28 if dist_to_target < 0.45 else 0.42, max_w_eff)
                target_w = max(-w_lim, min(w_lim, ang))
            else:
                speed = min(self.dock_v, max(0.08, 0.90 * dist_to_target))
                target_v = -speed
                # Çizgi üstünde engel varken katı şerit merkezlemesi kilitlenmeyi önlemek için kapatılır
                vision_corr = (
                    (0.7 * self.line_lat_err + 0.35 * self.line_yaw_err)
                    if (self.line_valid and not self.line_alignment_breakout_active)
                    else 0.0
                )
                cte_gain = 0.40 if flex_active else 1.4
                ang = 2.4 * heading_err - cte_gain * cte + vision_corr
                target_w = max(-max_w_eff, min(max_w_eff, ang))
        else:
            speed = min(max_v_eff * slow_scale, max(0.10, 1.10 * dist_to_target))
            if self.stance_mode == 'SAFE_ANGLED_HOLD' and (not fork_ctx['rear_safe_for_turn']):
                speed = min(speed, 0.16)
            if in_dropoff_retreat:
                # Bırakma sonrası palet ceplerinden çıkarken salınımsız düz geri çekilme
                speed = min(speed, 0.26)
                target_v = speed
                ang = 1.20 * heading_err - 0.45 * cte - 0.25 * self.angular_speed
                w_lim = min(0.22, max_w_eff)
                target_w = max(-w_lim, min(w_lim, ang))
            else:
                target_v = speed
                cte_gain = 0.45 if flex_active else 1.5
                ang = 2.3 * heading_err - cte_gain * cte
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

    def _evaluate_corridor_obstacle_state(self, moving_phases):
        """Rota koridoru ve hedef arkası kontrolünü gerçek LiDAR verisiyle işletir (0.18 m emniyet korunur)."""
        in_moving = self.phase in moving_phases
        if not in_moving:
            self.obstacle_detected = False
            self.corridor_speed_scale = 1.0
            self.current_blocking_xy = None
            return False

        # Geri yanaşmada (is_reverse_dock) ön noktalar değil, arka güvenlik duruşu geçerlidir
        is_rev = False
        if self.active_route and self.route_index < len(self.active_route):
            t_name = self.active_route[self.route_index]
            p_name = self.active_route[self.route_index - 1] if self.route_index > 0 else self.current_node
            is_rev = (p_name, t_name) in self.reverse_dock_segments

        info_fresh = (self.latest_obstacle_info is not None) and ((time.monotonic() - self.latest_obstacle_info_time) < 1.0)
        if is_rev or not info_fresh:
            self.obstacle_detected = bool(self.raw_obstacle_stop)
            self.corridor_speed_scale = 1.0 if is_rev else (0.0 if self.raw_obstacle_stop else self.raw_speed_scale)
            self.last_corridor_eval = {
                'path_blocked': bool(self.raw_obstacle_stop and not is_rev),
                'obstacle_behind_goal': False,
                'hard_stop': bool(self.raw_obstacle_stop),
                'min_route_obs_dist': self.min_obstacle_dist,
                'blocking_point': None,
                'speed_scale': self.corridor_speed_scale,
            }
            return self.obstacle_detected

        info = self.latest_obstacle_info
        fork_ctx = self.get_fork_load_context()
        stop_thresh = fork_ctx['safe_resume_m'] if self.obstacle_detected else fork_ctx['safe_stop_m']
        eff_corridor_hw = max(self.corridor_half_width, fork_ctx['half_width_m'] + 0.14)
        res = evaluate_route_obstacle_corridor(
            robot_x=self.robot_x,
            robot_y=self.robot_y,
            robot_yaw=self.robot_yaw,
            front_points_lidar=info.get('front_points', []),
            route_xy_remaining=self._remaining_route_xy(),
            corridor_half_width=eff_corridor_hw,
            stop_dist=stop_thresh,
            early_dist=self.early_detect_dist,
            hard_stop_dist=float(info.get('hard_stop_dist', self.min_obstacle_dist)),
            hard_stop_thresh=self.hard_stop_thresh,
        )
        self.last_corridor_eval = res
        self.corridor_speed_scale = float(res['speed_scale'])
        self.current_blocking_xy = res['blocking_point']

        # Hard tampon emniyeti (0.18 m..0.28 m) HER ZAMAN durdurur; aksi halde yalnızca rota koridorunu kesen engelde dur
        must_stop = bool(res['hard_stop'] or should_bypass_obstacle(res['path_blocked'], res['obstacle_behind_goal']))
        self.obstacle_detected = must_stop
        return must_stop

    # =========================================================================
    # ANA DURUM MAKİNESİ DÖNGÜSÜ (20 Hz)
    # =========================================================================
    def control_loop(self):
        self.publish_status()

        self.elec_tick += 1
        if self.elec_tick >= 4:
            self.elec_tick = 0
            self.publish_electrical_telemetry()

        self.stance_pub_tick += 1
        if self.stance_pub_tick >= 10:
            self.stance_pub_tick = 0
            self._publish_stance_state()

        if self.emergency_stop_active:
            self.state_id = RobotStatus.STATE_EMERGENCY_STOP
            self.plc_req_start_time = time.monotonic()
            self._reset_loop_tracker()
            self.stop_robot()
            # Yüklü E-Stop çatal kilidi (0.00 cm düşüş) korunur
            self.update_fork_effort_control(hold_pos=self.estop_fork_hold_pos)
            self._update_camera_and_video_lifecycle()
            return

        self.update_fork_effort_control()

        if self.manual_switch_active:
            self._reset_loop_tracker()
            self._update_camera_and_video_lifecycle()
            return

        # Kamera ve video yaşam döngüsü: yalnızca yanaşma, yük alma, yük bırakma (ve kısa Engel Bildirimi)
        self._update_camera_and_video_lifecycle()

        # 15 sn engel kuralı, periyodik ikaz sesi, kamera bildirimi ve geniş yan koridor dolaşması
        if self.bypass_active:
            self.execute_bypass_step()
            return

        moving_phases = (
            'ADV_MOVING', 'ADV_TO_DOOR', 'ADV_PASS_DOOR',
            'GO_TO_PICKUP', 'GO_TO_DOOR_OUT', 'PASS_DOOR_OUT',
            'GO_TO_DROPOFF', 'GO_TO_DOOR_RET', 'PASS_DOOR_RET',
            'GO_TO_START', 'GO_TO_CHARGER',
        )
        corridor_blocked_now = self._evaluate_corridor_obstacle_state(moving_phases)

        if self.phase in moving_phases:
            is_rev_now = False
            if self.active_route and self.route_index < len(self.active_route):
                t_n = self.active_route[self.route_index]
                p_n = self.active_route[self.route_index - 1] if self.route_index > 0 else self.current_node
                is_rev_now = (p_n, t_n) in self.reverse_dock_segments
            self._update_line_obstacle_lock_breakout(is_rev_now, self.get_fork_load_context())

        if corridor_blocked_now and self.phase in moving_phases and time.monotonic() > self.bypass_cooldown_until:
            self.plc_req_start_time = time.monotonic()
            self._reset_loop_tracker()
            self.stop_robot()
            self.obstacle_wait_sec += self.control_dt

            if (self.obstacle_wait_sec - self.last_beep_wait_sec) >= self.beep_interval_sec or not self.warning_sound_active:
                self.last_beep_wait_sec = self.obstacle_wait_sec
                self.publish_warning_sound(True)

            if not self.snapshot_sent_for_stop and self.obstacle_wait_sec >= self.snapshot_delay_sec:
                self.snapshot_sent_for_stop = True
                self.publish_obstacle_camera_alert()

            if self.obstacle_wait_sec >= self.bypass_wait_limit:
                if should_bypass_obstacle(
                    self.last_corridor_eval.get('path_blocked', False),
                    self.last_corridor_eval.get('obstacle_behind_goal', False),
                ):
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
                if self.start_delay_counter >= 16:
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
                self.idle_since_mono = time.monotonic()
                self.charge_status_text = f'Boşta ({self.idle_to_charger_sec:.0f} sn sonra şarj)'
                self.last_plc_rx = (
                    f'Tüm görev adımları tamamlandı ({len(self.mission_steps)}/{len(self.mission_steps)}) — '
                    f'{self.idle_to_charger_sec:.0f} sn işsizlik sonrası şarja geçilecek.'
                )
                self.phase = 'ALL_COMPLETED'
                self.state_id = RobotStatus.STATE_IDLE
                self.get_logger().info(
                    f'Tüm görev akışı tamamlandı; {self.idle_to_charger_sec:.0f} sn yeni görev gelmezse otomatik şarja geçilecek.'
                )
                return

            self.active_step = self.mission_steps[self.step_index]
            st_name = str(self.active_step.get('station', 'START'))
            action = str(self.active_step.get('action', 'visit'))

            # Boş keşif bittikten sonra okunan RF verilerinden dinamik eşleştirme ve dağıtım planı oluştur
            if action == 'plan_rf_missions':
                self._build_dynamic_delivery_plan_from_scanned_rf()
                self.step_index += 1
                return

            # Yük alındıktan sonra aynı alım istasyonuna geri dönme/döngü koruması
            if action == 'pickup' and st_name in self.picked_stations:
                self.get_logger().warn(f'{st_name} istasyonu zaten alındı; tekrar dönüş engellendi, sonraki adıma geçiliyor.')
                self.step_index += 1
                return

            label = str(self.active_step.get('label', f'{action}:{st_name}'))

            if action == 'scan':
                slot_lbl = str(self.active_step.get('slot', st_name))
                self.pickup_target = f'Keşif {slot_lbl} (?)'
                self.dropoff_target = 'RF Tarama'
            elif action == 'pickup':
                self.pickup_target = st_name
                known_rf_tgt = self.rf_target_by_station.get(st_name, '')
                self.dropoff_target = known_rf_tgt if known_rf_tgt else 'RF Tarama'
                self.expected_dropoff_station = known_rf_tgt
                self.mission_start_time = time.monotonic()
            elif action == 'dropoff':
                self.dropoff_target = st_name
                self.expected_dropoff_station = st_name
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
                if self.phase_timer >= 1.0:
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
                    # Çatalı indirmeden önce şasi salınımının sönümlenmesi için kısa kararlılık beklemesi
                    self.get_logger().info(
                        f'{st_name} istasyonunda duruş kararlılığı sağlanıp yük yumuşak indiriliyor '
                        f'(konum hatası: {self.goal_pos_error_m*100:.1f} cm, yön: {self.goal_yaw_error_deg:.1f}°).'
                    )
                elif action == 'scan':
                    self.phase = 'ADV_RF_SCANNING'
                    self.phase_timer = 0.0
                else:
                    self.get_logger().info(f'{st_name} istasyonu ziyareti tamamlandı.')
                    self.step_index += 1
                    self.phase = 'ADV_NEXT_STEP'

        elif self.phase == 'ADV_RF_SCANNING':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.phase_timer += self.control_dt
            slot_key = str((self.active_step or {}).get('slot', ''))
            # RF etiketi okunduğu anda (veya en fazla 0.8 sn sonra) sonraki keşif slotuna geç
            if (slot_key and slot_key in self.discovered_slots and self.phase_timer >= 0.15) or self.phase_timer >= 0.85:
                self.step_index += 1
                self.phase = 'ADV_NEXT_STEP'

        elif self.phase == 'ADV_PICKING_UP':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.command_fork_height(0.15)
            self.phase_timer += self.control_dt
            if (self.fork_pos >= 0.135 and self.phase_timer >= 0.85) or self.phase_timer >= 4.5:
                self.is_loaded = True
                src_st = str((self.active_step or {}).get('station', self.current_node))
                self.picked_stations.add(src_st)
                self.carried_rfid_tag = self.station_rfid_seen.get(src_st, self.last_rfid_tag)

                # Çalışma anında keşfedilen eşleşmeden bırakma hedefini al
                matched = self.rf_matched_pairs.get(src_st)
                rf_tgt = (matched or {}).get('target') or self.rf_target_by_station.get(src_st, 'D')
                if src_st in self.rf_matched_pairs:
                    self.rf_matched_pairs[src_st]['status'] = f'TAŞINIYOR -> {rf_tgt}'
                self.expected_dropoff_station = rf_tgt
                self.dropoff_target = rf_tgt
                self.get_logger().info(
                    f'Yük kaldırıldı ({src_st}, çatal: {self.fork_pos*100:.1f} cm) -> '
                    f'Dinamik RF bırakma hedefi: {rf_tgt} (geri dönüş yok, doğrudan hedefe ilerleniyor).'
                )
                self._publish_station_layout()
                self._publish_rf_decision()
                self.step_index += 1
                self.phase = 'ADV_NEXT_STEP'

        elif self.phase == 'ADV_DROPPING_OFF':
            self.state_id = RobotStatus.STATE_TASK_PROCESSING
            self.stop_robot()
            self.phase_timer += self.control_dt
            # İlk 0.25 sn (veya hız tam sönümlenene kadar) şasiyi stabilize et, ardından çatalı yumuşak indir
            settled = (self.phase_timer >= 0.25) or (abs(self.linear_speed) < 0.015 and abs(self.angular_speed) < 0.03)
            if settled:
                self.command_fork_height(0.0)
            if (self.fork_pos <= 0.014 and self.phase_timer >= 1.25) or self.phase_timer >= 5.0:
                self.is_loaded = False
                self.load_delivered_flag = True
                self.completed_missions += 1
                drop_st = str((self.active_step or {}).get('station', self.current_node))
                self.delivered_stations.add(drop_st)
                if drop_st in self.dropoff_zone_rules:
                    self.dropoff_zone_rules[drop_st]['occupied'] = True
                if self.pickup_target in self.rf_matched_pairs:
                    self.rf_matched_pairs[self.pickup_target]['status'] = f'TESLİM EDİLDİ ({drop_st})'
                # Bırakma sonrası paletten salınımsız düz çekilme penceresi
                self.dropoff_retreat_until = time.monotonic() + 1.8
                self.resume_ramp_until = time.monotonic() + 1.4
                self.expected_dropoff_station = ''
                self.carried_rfid_tag = ''
                self.send_plc_request(
                    'LOAD_DELIVERED',
                    payload=f'{self.pickup_target}->{drop_st}',
                )
                self.pending_plc_future = None
                self._publish_rf_decision()
                self.get_logger().info(
                    f'Yük sönümlü/yumuşak indirildi ({drop_st}, çatal: {self.fork_pos*100:.1f} cm, tamamlanan teslimat: {self.completed_missions}/3).'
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
            if (self.fork_pos >= 0.135 and self.phase_timer >= 0.85) or self.phase_timer >= 4.5:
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
                if self.phase_timer >= 1.0:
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
            if (self.fork_pos <= 0.015 and self.phase_timer >= 0.85) or self.phase_timer >= 4.5:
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
                if self.phase_timer >= 1.0:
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
            self.charge_status_text = 'Şarj istasyonuna gidiliyor'
            if self.execute_route_step():
                self.stop_robot()
                self.phase = 'CHARGING'
                self.phase_timer = 0.0
                self.charge_status_text = 'Şarj oluyor'
                self.last_plc_rx = f'Şarj istasyonuna bağlandı — Şarj oluyor (%{self.battery_pct:.1f})'
                self.get_logger().info(f'Şarj istasyonuna yanaşıldı, Şarj oluyor (başlangıç pil: %{self.battery_pct:.1f}).')

        elif self.phase == 'CHARGING':
            self.state_id = RobotStatus.STATE_IDLE
            self.stop_robot()
            # Panelde canlı dolumun net izlenebilmesi için kontrollü pil artışı (+3.0 %/sn)
            self.battery_pct = min(100.0, self.battery_pct + 3.0 * self.control_dt)
            self.charge_status_text = f'Şarj oluyor (%{self.battery_pct:.1f})'
            self.last_plc_rx = f'Şarj oluyor — Pil seviyesi: %{self.battery_pct:.1f}'
            if self.battery_pct >= 99.9:
                self.battery_pct = 100.0
                self.going_to_charger = False
                self.charging_completed = True
                self.charge_status_text = 'Şarj tamamlandı (%100)'
                self.last_plc_rx = 'Şarj tamamlandı (%100) — Yeni görev bekleniyor.'
                self.get_logger().info('Şarj tamamlandı (%100).')
                if self.idle_charge_triggered or (self.mission_mode == 'advanced_abcd' and self.step_index >= len(self.mission_steps)):
                    self.phase = 'ALL_COMPLETED'
                    self.state_id = RobotStatus.STATE_IDLE
                elif self.mission_mode == 'advanced_abcd':
                    self.charging_completed = False
                    self.phase = 'ADV_NEXT_STEP'
                else:
                    self.charging_completed = False
                    self.assign_route('CHARGER', 'START')
                    self.phase = 'GO_TO_START'

        elif self.phase in ('COMPLETED', 'ALL_COMPLETED'):
            self.state_id = RobotStatus.STATE_IDLE
            self.stop_robot()
            if (not self.charging_completed) and (not self.going_to_charger) and (not self.is_loaded):
                if self.idle_since_mono is None:
                    self.idle_since_mono = time.monotonic()
                idle_elapsed = time.monotonic() - self.idle_since_mono
                rem_idle = max(0.0, self.idle_to_charger_sec - idle_elapsed)
                self.charge_status_text = f'Boşta ({rem_idle:.1f} sn sonra şarj)'
                if idle_elapsed >= self.idle_to_charger_sec:
                    self.going_to_charger = True
                    self.idle_charge_triggered = True
                    self.charge_status_text = 'Şarj istasyonuna gidiliyor'
                    self.last_plc_rx = (
                        f'{self.idle_to_charger_sec:.0f} sn işsizlik sonrası şarj istasyonuna gidiliyor (Pil: %{self.battery_pct:.1f}).'
                    )
                    self.get_logger().info(
                        f'Tüm görevler tamamlandı ve {self.idle_to_charger_sec:.1f} sn işsiz kalındı; '
                        f'otomatik şarj istasyonuna (CHARGER) yöneliniyor (Pil: %{self.battery_pct:.1f}).'
                    )
                    self.assign_route(self.current_node, 'CHARGER')
                    self.phase = 'GO_TO_CHARGER'
                    self.state_id = RobotStatus.STATE_RETURNING_HOME

    def publish_status(self):
        msg = RobotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.state_id = self.state_id
        if self.phase == 'CHARGING':
            msg.state_name = f'Şarj oluyor (%{self.battery_pct:.1f})'
        elif self.phase == 'GO_TO_CHARGER':
            msg.state_name = 'Şarj istasyonuna gidiliyor'
        elif self.phase in ('ALL_COMPLETED', 'COMPLETED') and self.charging_completed:
            msg.state_name = 'Şarj tamamlandı (%100) — Göreve hazır'
        else:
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
        node._stop_task_video_recording()
        node._set_front_camera_enabled(False, reason='düğüm kapanışı')
        node._set_rear_camera_enabled(False, reason='düğüm kapanışı')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

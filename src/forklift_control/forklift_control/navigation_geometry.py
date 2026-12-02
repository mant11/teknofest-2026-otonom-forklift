#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Navigasyon geometrisi, engel koridoru değerlendirmesi, yan koridor dolaşma (bypass)
ve bölünmüş ekran (ön + arka kamera) video karesi birleştirme yardımcıları.

Tüm fonksiyonlar saf (durumsuz) yardımcılar olarak ayrıştırılmıştır; böylece hem
görev düğümünde okunabilirlik artar hem de birim testleri kolaylaşır.
"""

import math
import cv2
import numpy as np


def normalize_angle(angle: float) -> float:
    """Açıyı [-pi, +pi] aralığına indirger."""
    return math.atan2(math.sin(angle), math.cos(angle))


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Kuaterniyon yöneliminden düzlemsel yaw açısını (rad) hesaplar."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def compute_graduated_speed_scale(
    dist_m: float,
    stop_dist_m: float = 0.55,
    early_dist_m: float = 2.60,
) -> float:
    """Engel mesafesine göre erken algılama penceresinden duruş sınırına 3 kademeli hız çarpanı."""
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
    """Engel rota koridorunu gerçekten kesmiyorsa veya hedefin arkasındaysa bypass başlatmaz."""
    if obstacle_behind_goal:
        return False
    return bool(path_blocked)


def should_record_task_video(phase: str, is_docking_approach: bool = False) -> bool:
    """Görev video kaydını yalnızca yanaşma, yük alma ve yük bırakma aşamalarında açık tutar."""
    phase_name = str(phase or '').strip()
    if phase_name in ('ADV_PICKING_UP', 'PICKING_UP', 'ADV_DROPPING_OFF', 'DROPPING_OFF'):
        return True
    if is_docking_approach and phase_name in ('ADV_MOVING', 'GO_TO_PICKUP', 'GO_TO_DROPOFF'):
        return True
    return phase_name.lower() in {'approach', 'approach_pick', 'pick', 'approach_drop', 'drop'}


def compose_split_camera_frame(
    front_bgr,
    rear_bgr,
    overlay_text: str,
    pane_w: int = 640,
    pane_h: int = 480,
):
    """
    Sol yarıda ön kamera, sağ yarıda arka/çatal kamerası olacak şekilde yatay bölünmüş
    1280x480 kare üretir. Tek kamera görüntüsü gelirse eksik yarı için güvenli yedek çizer.
    """
    def _prepare_pane(image, fallback_label: str):
        if image is not None and getattr(image, 'size', 0) > 0:
            if image.shape[1] != pane_w or image.shape[0] != pane_h:
                return cv2.resize(image, (pane_w, pane_h), interpolation=cv2.INTER_AREA)
            return image.copy()
        blank = np.full((pane_h, pane_w, 3), (18, 24, 34), dtype=np.uint8)
        cv2.putText(
            blank, fallback_label, (pane_w // 2 - 155, pane_h // 2),
            cv2.FONT_HERSHEY_SIMPLEX, 0.72, (160, 180, 205), 2, cv2.LINE_AA,
        )
        return blank

    left_pane = _prepare_pane(front_bgr, 'ON KAMERA BEKLENIYOR')
    right_pane = _prepare_pane(rear_bgr, 'ARKA KAMERA BEKLENIYOR')
    combined = np.hstack((left_pane, right_pane))
    total_w = combined.shape[1]

    # Orta dikey ayırıcı ve üst telemetri şeridi (saat, (x, y), aşama, istasyon)
    cv2.line(combined, (pane_w, 36), (pane_w, pane_h), (255, 220, 0), 2)
    cv2.rectangle(combined, (0, 0), (total_w, 36), (12, 18, 28), -1)
    cv2.putText(
        combined, overlay_text, (12, 24),
        cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 235, 255), 2, cv2.LINE_AA,
    )

    # Alt sol/sağ kamera etiketleri
    cv2.rectangle(combined, (8, pane_h - 30), (195, pane_h - 6), (12, 18, 28), -1)
    cv2.putText(
        combined, 'SOL: ON KAMERA', (14, pane_h - 13),
        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (125, 235, 255), 1, cv2.LINE_AA,
    )
    cv2.rectangle(combined, (pane_w + 8, pane_h - 30), (pane_w + 275, pane_h - 6), (12, 18, 28), -1)
    cv2.putText(
        combined, 'SAG: ARKA / CATAL KAMERASI', (pane_w + 14, pane_h - 13),
        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (135, 255, 175), 1, cv2.LINE_AA,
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

    Kurallar:
    - Ön tampon emniyet sınırı (0.18 m LiDAR / 0.28 m hard stop) her koşulda korunur.
    - Robot son hedef noktasına zaten ulaştıysa (<= 0.08 m, yalnızca yönelim hizası yapıyorsa)
      hedefin arkasındaki duvar sahte engel/bypass tetiklemez.
    - Engel koridor dışındaysa veya hedefin arkasındaysa bypass açılmaz.
    """
    cos_y = math.cos(robot_yaw)
    sin_y = math.sin(robot_yaw)
    hard_stop = math.isfinite(hard_stop_dist) and (hard_stop_dist <= hard_stop_thresh)

    remaining_list = list(route_xy_remaining or [])
    at_final_goal = (
        len(remaining_list) == 1
        and math.hypot(float(remaining_list[0][0]) - robot_x, float(remaining_list[0][1]) - robot_y) <= 0.08
    )
    if at_final_goal:
        return {
            'path_blocked': False,
            'obstacle_behind_goal': True,
            'hard_stop': bool(hard_stop),
            'min_route_obs_dist': float(hard_stop_dist if hard_stop else 15.0),
            'blocking_point': None,
            'speed_scale': 0.0 if hard_stop else 1.0,
        }

    # Kalan rota segmentlerini oluştur
    pts = [(float(robot_x), float(robot_y))]
    for wx, wy in remaining_list:
        if math.hypot(wx - pts[-1][0], wy - pts[-1][1]) > 0.03:
            pts.append((float(wx), float(wy)))
    if len(pts) < 2:
        pts.append((robot_x + early_dist * cos_y, robot_y + early_dist * sin_y))

    segments = []
    cum = 0.0
    max_lookahead = early_dist + 0.65
    for idx in range(len(pts) - 1):
        ax, ay = pts[idx]
        bx, by = pts[idx + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len < 1e-3:
            continue
        segments.append((
            ax, ay, bx, by, seg_len,
            (bx - ax) / seg_len, (by - ay) / seg_len,
            cum, idx == len(pts) - 2,
        ))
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

        # LiDAR base_link merkezinden +0.20 m öndedir
        wx = robot_x + (0.20 + lx) * cos_y - ly * sin_y
        wy = robot_y + (0.20 + lx) * sin_y + ly * cos_y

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
            ax, ay, _bx, _by, seg_len, ux, uy, _cum_len, _is_last = segments[0]
            dx = wx - ax
            dy = wy - ay
            s_proj = dx * ux + dy * uy
            lat = abs(-dx * uy + dy * ux)
            if lat <= corridor_half_width and (seg_len + 0.05) < s_proj <= (early_dist + 0.65):
                saw_behind_goal = True

    if hard_stop:
        min_eff = min(min_route_obs_dist, hard_stop_dist)
        speed_scale = 0.0
    else:
        min_eff = min_route_obs_dist
        speed_scale = 0.0 if path_blocked else compute_graduated_speed_scale(
            min_route_obs_dist, stop_dist, early_dist
        )

    return {
        'path_blocked': bool(path_blocked),
        'obstacle_behind_goal': bool(saw_behind_goal and not path_blocked),
        'hard_stop': bool(hard_stop),
        'min_route_obs_dist': float(min_eff if math.isfinite(min_eff) else 15.0),
        'blocking_point': blocking_point or closest_corridor_pt,
        'speed_scale': float(speed_scale),
    }


def _point_clear_of_arena_and_obstacles(px: float, py: float, active_obstacles, obs_xy=None) -> bool:
    """Noktanın arena dış duvarları, orta bölme duvarı ve aktif engellerden güvenli uzaklığını doğrular."""
    if px < -6.30 or px > 6.30 or py < -3.90 or py > 3.90:
        return False
    # Orta bölme duvarı (kapı açıklığı y in [-1.80, -0.20] hariç)
    if abs(px) < 0.80 and (py > -0.32 or py < -1.68):
        return False
    if obs_xy is not None and math.hypot(px - obs_xy[0], py - obs_xy[1]) < 0.72:
        return False
    for obs in (active_obstacles or []):
        try:
            ox = float(obs.get('x'))
            oy = float(obs.get('y'))
            if obs_xy is not None and math.hypot(ox - obs_xy[0], oy - obs_xy[1]) < 0.45:
                continue
            if math.hypot(px - ox, py - oy) < 0.68:
                return False
        except Exception:
            continue
    return True


def _sample_route_point_at_distance(
    robot_x: float,
    robot_y: float,
    route_xy_remaining,
    target_dist: float,
    fallback_ux: float,
    fallback_uy: float,
):
    """Hedef rota hattı üzerinde belirtilen ileri mesafedeki yeniden bağlanma noktasını döndürür."""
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
    Engelin köşesine takılmadan çatal/yük kuyruk payını (fork_tail_overhang) koruyarak
    geniş yan koridordan 4 güvenli ara noktalı bypass rotası üretir.
    """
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
    clear_along = obs_along + max(1.55, fork_tail_overhang + 0.52) + max(0.0, extra_clear)
    rejoin_along = clear_along + 0.80

    obs_xy = (obs_x, obs_y)
    best = None

    for side_name, nx, ny, sc_side, sc_front in (
        ('sol', left_nx, left_ny, side_left_clear, front_left_clear),
        ('sağ', right_nx, right_ny, side_right_clear, front_right_clear),
    ):
        for d_lat in candidate_offsets:
            wp_entry = (robot_x + entry_along * line_ux + d_lat * nx, robot_y + entry_along * line_uy + d_lat * ny)
            wp_pass = (robot_x + pass_along * line_ux + d_lat * nx, robot_y + pass_along * line_uy + d_lat * ny)
            wp_clear = (robot_x + clear_along * line_ux + d_lat * nx, robot_y + clear_along * line_uy + d_lat * ny)
            wp_rejoin = _sample_route_point_at_distance(
                robot_x, robot_y, route_xy_remaining, rejoin_along, line_ux, line_uy
            )
            if math.hypot(wp_rejoin[0] - obs_x, wp_rejoin[1] - obs_y) < 0.95:
                wp_rejoin = (
                    max(-6.25, min(6.25, robot_x + (obs_along + 1.95) * line_ux)),
                    max(-3.85, min(3.85, robot_y + (obs_along + 1.95) * line_uy)),
                )

            wps = [wp_entry, wp_pass, wp_clear, wp_rejoin]
            valid = True
            prev_pt = (robot_x, robot_y)
            for idx, wp in enumerate(wps):
                if not _point_clear_of_arena_and_obstacles(wp[0], wp[1], active_obstacles, obs_xy=obs_xy):
                    valid = False
                    break
                mid_x = 0.5 * (prev_pt[0] + wp[0])
                mid_y = 0.5 * (prev_pt[1] + wp[1])
                mid_obs = obs_xy if idx in (0, 1, 2) else None
                if not _point_clear_of_arena_and_obstacles(mid_x, mid_y, active_obstacles, obs_xy=mid_obs):
                    valid = False
                    break
                prev_pt = wp

            if not valid:
                continue

            score = min(float(sc_side), float(sc_front)) + 0.45 * d_lat
            if best is None or score > best[0]:
                best = (score, side_name, wps, d_lat)

    if best is not None:
        return best[1], best[2], best[3]

    # En dar güvenli yedek (arena sınırları içinde)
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

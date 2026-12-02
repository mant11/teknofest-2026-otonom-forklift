#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
Canlı 2B LiDAR Haritalama (OccupancyGrid /map) ve Robot İz (Trail) Düğümü

Özellikler:
- /scan + /localization/odom (yoksa /diff_drive_controller/odom) ile dünya koordinatlı
  (map çerçevesi, 0.05 m çözünürlük) sürüklenmesiz log-odds doluluk haritası üretir.
- /map (nav_msgs/OccupancyGrid, TRANSIENT_LOCAL) yayınlayarak RViz2, Nav2 ve Web
  Kontrol Paneli ile tam uyumlu çalışır.
- /mission/robot_trail (nav_msgs/Path) ile robotun kat ettiği gerçek izi yayınlar.
"""

import json
import math
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class LiveMapBuilderNode(Node):
    def __init__(self):
        super().__init__('live_map_builder_node')

        self.declare_parameter('map_resolution', 0.05)
        self.declare_parameter('map_origin_x', -8.0)
        self.declare_parameter('map_origin_y', -5.5)
        self.declare_parameter('map_width_m', 16.0)
        self.declare_parameter('map_height_m', 11.0)
        self.declare_parameter('lidar_offset_x', 0.20)
        self.declare_parameter('min_valid_range_m', 0.18)
        self.declare_parameter('max_valid_range_m', 14.5)
        self.declare_parameter('spawn_x', -5.2)
        self.declare_parameter('spawn_y', -2.15)
        self.declare_parameter('spawn_yaw', 1.57079632679)
        self.declare_parameter('trail_min_step_m', 0.08)

        self.res = float(self.get_parameter('map_resolution').value)
        self.origin_x = float(self.get_parameter('map_origin_x').value)
        self.origin_y = float(self.get_parameter('map_origin_y').value)
        width_m = float(self.get_parameter('map_width_m').value)
        height_m = float(self.get_parameter('map_height_m').value)
        self.lidar_offset_x = float(self.get_parameter('lidar_offset_x').value)
        self.min_range = float(self.get_parameter('min_valid_range_m').value)
        self.max_range = float(self.get_parameter('max_valid_range_m').value)
        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        self.trail_min_step = float(self.get_parameter('trail_min_step_m').value)

        self.grid_w = int(round(width_m / self.res))
        self.grid_h = int(round(height_m / self.res))

        # Log-odds haritası: NaN = bilinmeyen (-1), negatif = boş (0), pozitif = dolu (100)
        self.log_odds = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)
        self.seen_mask = np.zeros((self.grid_h, self.grid_w), dtype=bool)

        self.robot_x = self.spawn_x
        self.robot_y = self.spawn_y
        self.robot_yaw = self.spawn_yaw
        self.loc_odom_received = False
        self.pose_ready = False
        self.scan_count = 0

        self.trail_poses = []
        self.last_trail_xy = None

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_map = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.pub_trail = self.create_publisher(Path, '/mission/robot_trail', 5)

        self.sub_loc = self.create_subscription(
            Odometry, '/localization/odom', self.loc_odom_cb, 20)
        self.sub_odom = self.create_subscription(
            Odometry, '/diff_drive_controller/odom', self.odom_cb, 20)
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, 10)
        self.sub_cleared = self.create_subscription(
            String, '/safety/obstacle_cleared', self.obstacle_cleared_cb, 10)

        self.timer_pub = self.create_timer(0.5, self.publish_outputs)

        self.get_logger().info(
            f'Canlı 2B LiDAR Haritalama Düğümü Aktif '
            f'({self.grid_w}x{self.grid_h} @ {self.res:.2f} m -> /map, /mission/robot_trail).'
        )

    def _record_trail(self, x: float, y: float, yaw: float):
        if self.last_trail_xy is not None:
            if math.hypot(x - self.last_trail_xy[0], y - self.last_trail_xy[1]) < self.trail_min_step:
                return
        self.last_trail_xy = (x, y)
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.z = math.sin(yaw * 0.5)
        ps.pose.orientation.w = math.cos(yaw * 0.5)
        self.trail_poses.append(ps)
        if len(self.trail_poses) > 4000:
            self.trail_poses = self.trail_poses[-4000:]

    def loc_odom_cb(self, msg: Odometry):
        self.loc_odom_received = True
        self.pose_ready = True
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.robot_yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        self._record_trail(self.robot_x, self.robot_y, self.robot_yaw)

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
        self._record_trail(self.robot_x, self.robot_y, self.robot_yaw)

    def obstacle_cleared_cb(self, msg: String):
        """Dinamik engel kaldırıldığında yalnızca o engele ait harita hücrelerini temizle (diğer aktif engelleri ve duvarları koru)."""
        try:
            data = json.loads(msg.data)
            ox = data.get('x')
            oy = data.get('y')
            radius = float(data.get('radius', 0.68))
            remaining_obs = data.get('remaining_obstacles', []) or []
        except Exception:
            return
        if ox is None or oy is None:
            return
        ox = float(ox)
        oy = float(oy)
        x_min = max(0, int(math.floor((ox - radius - self.origin_x) / self.res)))
        x_max = min(self.grid_w - 1, int(math.ceil((ox + radius - self.origin_x) / self.res)))
        y_min = max(0, int(math.floor((oy - radius - self.origin_y) / self.res)))
        y_max = min(self.grid_h - 1, int(math.ceil((oy + radius - self.origin_y) / self.res)))
        if x_max < x_min or y_max < y_min:
            return

        xs = self.origin_x + (np.arange(x_min, x_max + 1, dtype=np.float32) + 0.5) * self.res
        ys = self.origin_y + (np.arange(y_min, y_max + 1, dtype=np.float32) + 0.5) * self.res
        gx_grid, gy_grid = np.meshgrid(xs, ys)
        in_circle = ((gx_grid - ox) ** 2 + (gy_grid - oy) ** 2) <= (radius ** 2)
        # Sabit dış duvarlar ve orta bölme duvarı korunur
        is_outer_wall = (np.abs(gx_grid) > 6.72) | (np.abs(gy_grid) > 4.22)
        is_mid_wall = (np.abs(gx_grid) < 0.28) & ((gy_grid > -0.22) | (gy_grid < -1.78))
        clear_mask = in_circle & (~is_outer_wall) & (~is_mid_wall)

        # Sahnede kalmaya devam eden diğer aktif engellerin hücrelerini silme
        for rem in remaining_obs:
            try:
                rx = float(rem.get('x'))
                ry = float(rem.get('y'))
                near_rem = ((gx_grid - rx) ** 2 + (gy_grid - ry) ** 2) <= (0.38 ** 2)
                clear_mask = clear_mask & (~near_rem)
            except Exception:
                continue

        sub_lo = self.log_odds[y_min:y_max + 1, x_min:x_max + 1]
        sub_seen = self.seen_mask[y_min:y_max + 1, x_min:x_max + 1]
        sub_lo[clear_mask] = -2.5
        sub_seen[clear_mask] = True
        self.publish_outputs()
        self.get_logger().info(f'Dinamik engel harita hücreleri temizlendi: ({ox:.2f}, {oy:.2f}) m.')

    def scan_cb(self, msg: LaserScan):
        if not self.pose_ready:
            return
        self.scan_count += 1
        # 15 Hz taramada her 2. taramayı işleyerek CPU yükünü <%1 tut
        if self.scan_count % 2 != 0:
            return

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        n = ranges.shape[0]
        if n == 0:
            return

        # 720 ışından her 2. ışın (360 açı = 1 derece çözünürlük, çok net harita)
        step = 2 if n >= 360 else 1
        r_sub = ranges[::step]
        idx = np.arange(0, n, step, dtype=np.float32)
        angles = msg.angle_min + idx * msg.angle_increment + self.robot_yaw

        lx = self.robot_x + self.lidar_offset_x * math.cos(self.robot_yaw)
        ly = self.robot_y + self.lidar_offset_x * math.sin(self.robot_yaw)

        valid_hit = np.isfinite(r_sub) & (r_sub >= self.min_range) & (r_sub <= min(self.max_range, msg.range_max - 0.05))
        free_only = np.isinf(r_sub) | (r_sub > min(self.max_range, msg.range_max - 0.05))

        cos_a = np.cos(angles)
        sin_a = np.sin(angles)

        # Boş alan ışın örneklemesi (vektörel ray-marching)
        ray_len = np.where(valid_hit, np.maximum(0.0, r_sub - self.res), np.where(free_only, 8.0, 0.0))
        active = ray_len > self.res
        if np.any(active):
            rl = ray_len[active]
            ca = cos_a[active]
            sa = sin_a[active]
            # 0.05 m adım aralığıyla en fazla ~160 örnek (sabit t grid)
            max_steps = min(140, int(np.ceil(float(np.max(rl)) / (self.res * 1.1))))
            if max_steps > 0:
                fracs = np.linspace(0.05, 0.98, max_steps, dtype=np.float32)[None, :]
                dists = rl[:, None] * fracs
                fx = lx + dists * ca[:, None]
                fy = ly + dists * sa[:, None]
                gx = np.floor((fx - self.origin_x) / self.res).astype(np.int32)
                gy = np.floor((fy - self.origin_y) / self.res).astype(np.int32)
                in_b = (gx >= 0) & (gx < self.grid_w) & (gy >= 0) & (gy < self.grid_h)
                gx = gx[in_b]
                gy = gy[in_b]
                self.seen_mask[gy, gx] = True
                self.log_odds[gy, gx] = np.maximum(-4.0, self.log_odds[gy, gx] - 0.65)

        # Engel / duvar vuruş hücreleri (dinamik engellerin hızlı silinmesi için tavan 3.5)
        if np.any(valid_hit):
            hx = lx + r_sub[valid_hit] * cos_a[valid_hit]
            hy = ly + r_sub[valid_hit] * sin_a[valid_hit]
            gx = np.floor((hx - self.origin_x) / self.res).astype(np.int32)
            gy = np.floor((hy - self.origin_y) / self.res).astype(np.int32)
            in_b = (gx >= 0) & (gx < self.grid_w) & (gy >= 0) & (gy < self.grid_h)
            gx = gx[in_b]
            gy = gy[in_b]
            self.seen_mask[gy, gx] = True
            self.log_odds[gy, gx] = np.minimum(3.5, self.log_odds[gy, gx] + 1.25)

    def publish_outputs(self):
        now = self.get_clock().now().to_msg()

        # 1) OccupancyGrid (/map)
        probs = 1.0 / (1.0 + np.exp(-self.log_odds))
        grid_vals = np.where(self.seen_mask, np.round(probs * 100.0).astype(np.int8), np.int8(-1))

        occ = OccupancyGrid()
        occ.header.stamp = now
        occ.header.frame_id = 'map'
        occ.info.map_load_time = now
        occ.info.resolution = float(self.res)
        occ.info.width = self.grid_w
        occ.info.height = self.grid_h
        occ.info.origin.position.x = float(self.origin_x)
        occ.info.origin.position.y = float(self.origin_y)
        occ.info.origin.position.z = 0.0
        occ.info.origin.orientation.w = 1.0
        occ.data = grid_vals.ravel().tolist()
        self.pub_map.publish(occ)

        # 2) Robot İz Yolu (/mission/robot_trail)
        if self.trail_poses:
            path = Path()
            path.header.stamp = now
            path.header.frame_id = 'map'
            path.poses = list(self.trail_poses)
            self.pub_trail.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = LiveMapBuilderNode()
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

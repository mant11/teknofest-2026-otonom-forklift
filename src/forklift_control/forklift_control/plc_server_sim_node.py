#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
Madde 3.1.1-3 & 9 ve Senaryo Adım 2-4, 8-11:
Endüstriyel PLC / Fabrika Otomasyon Sistemi Simülatörü ve Kontrollü Kapı Denetleyicisi
"""

import json
import random
import socket
import threading
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String
from forklift_interfaces.srv import PlcCommand


class PlcServerSimNode(Node):
    def __init__(self):
        super().__init__('plc_server_sim_node')

        self.declare_parameter('tcp_host', '0.0.0.0')
        self.declare_parameter('tcp_port', 5020)
        self.declare_parameter('door_open_delay_sec', 1.5)
        self.declare_parameter('force_pickup', '')
        self.declare_parameter('force_dropoff', '')

        self.tcp_host = str(self.get_parameter('tcp_host').value)
        self.tcp_port = int(self.get_parameter('tcp_port').value)
        self.door_open_delay_sec = float(self.get_parameter('door_open_delay_sec').value)
        self.force_pickup = str(self.get_parameter('force_pickup').value).strip()
        self.force_dropoff = str(self.get_parameter('force_dropoff').value).strip()

        self.pickup_points = ['A1', 'A2', 'A3']
        self.dropoff_points = ['B1', 'B2', 'B3']

        self.assigned_pickup = ''
        self.assigned_dropoff = ''
        self.door_is_open = False
        self.door_target_pos = 0.0

        self.pub_door = self.create_publisher(Float64, '/plc_door/cmd_pos', 10)
        self.pub_log = self.create_publisher(String, '/plc/log', 20)
        self.srv_plc = self.create_service(PlcCommand, '/plc/command', self.handle_plc_service)

        # Kapıyı başlangıçta kapalı (0.0 m) konuma getir ve hedefi periyodik yayınla
        self.set_door_position(0.0)
        self.door_timer = self.create_timer(0.5, self.publish_door_target_cb)

        # Saha Wi-Fi Ağı TCP Soket Sunucusu (Gerçek PLC / Harici İstemci Uyumluluğu)
        self.tcp_thread = threading.Thread(target=self.run_tcp_server, daemon=True)
        self.tcp_thread.start()

        self.publish_log(
            f'Endüstriyel PLC Sistemi Hazır (ROS 2 Servis: /plc/command | TCP Port: {self.tcp_port}).'
        )

    def publish_door_target_cb(self):
        msg = Float64()
        msg.data = float(self.door_target_pos)
        self.pub_door.publish(msg)

    def publish_log(self, text: str):
        self.get_logger().info(f'[PLC] {text}')
        msg = String()
        msg.data = f'[{time.strftime("%H:%M:%S")}] {text}'
        self.pub_log.publish(msg)

    def set_door_position(self, pos_m: float):
        self.door_target_pos = float(pos_m)
        msg = Float64()
        msg.data = self.door_target_pos
        self.pub_door.publish(msg)
        self.door_is_open = (pos_m > 0.5)

    def process_event(self, robot_id: str, event_type: str, current_node: str, payload: str) -> dict:
        event = event_type.upper().strip()

        # Senaryo Adım 2-4: Bağlantı Teyidi ve Rastgele Alma/Bırakma Noktası Üretimi
        if event == 'CONNECT_AND_REQUEST_TASK':
            self.assigned_pickup = (
                self.force_pickup if self.force_pickup in self.pickup_points
                else random.choice(self.pickup_points)
            )
            self.assigned_dropoff = (
                self.force_dropoff if self.force_dropoff in self.dropoff_points
                else random.choice(self.dropoff_points)
            )
            self.set_door_position(0.0)
            info = (
                f'İletişim teyit edildi ({robot_id}). Rastgele Görev Atandı -> '
                f'Alma: {self.assigned_pickup}, Bırakma: {self.assigned_dropoff}'
            )
            self.publish_log(info)
            return {
                'accepted': True,
                'command': 'TASK_ASSIGNED',
                'pickup_target': self.assigned_pickup,
                'dropoff_target': self.assigned_dropoff,
                'door_open': False,
                'message': info,
            }

        # Senaryo Adım 8 & 10: Kontrollü Kapı Geçiş Noktası (q5 Gidiş / q6 Dönüş)
        elif event in ('AT_DOOR_Q5', 'AT_DOOR_Q6'):
            self.publish_log(
                f'Robot ({robot_id}) kapı kontrol noktasına ({current_node}) ulaştı. '
                f'Kapı açılıyor ({self.door_open_delay_sec:.1f} sn)...'
            )
            self.set_door_position(1.55)
            info = f'Kapı ({current_node}) açıldı. GEÇEBİLİRSİN (DOOR_OPEN_PROCEED).'
            self.publish_log(info)
            return {
                'accepted': True,
                'command': 'DOOR_OPEN_PROCEED',
                'pickup_target': self.assigned_pickup,
                'dropoff_target': self.assigned_dropoff,
                'door_open': True,
                'message': info,
            }

        # Kapıdan Geçiş Tamamlandı -> Kapıyı Kapat
        elif event == 'DOOR_PASSED':
            self.set_door_position(0.0)
            info = f'Robot ({robot_id}) kapıdan geçti ({current_node}). Kontrollü kapı kapatıldı.'
            self.publish_log(info)
            return {
                'accepted': True,
                'command': 'DOOR_CLOSED_ACK',
                'pickup_target': self.assigned_pickup,
                'dropoff_target': self.assigned_dropoff,
                'door_open': False,
                'message': info,
            }

        # Senaryo Adım 9: Yük Bırakma Noktasına Teslim Edildi Bildirimi
        elif event == 'LOAD_DELIVERED':
            info = (
                f'Robot ({robot_id}) yükü teslim noktasına ({current_node}) bıraktı. '
                'Başlangıç/bekleme alanına dönüş onaylandı.'
            )
            self.publish_log(info)
            return {
                'accepted': True,
                'command': 'RETURN_TO_WAITING_AREA',
                'pickup_target': self.assigned_pickup,
                'dropoff_target': self.assigned_dropoff,
                'door_open': self.door_is_open,
                'message': info,
            }

        # Senaryo Adım 11: Bekleme Noktasına Varış ve Görev Tamamlama Bildirimi
        elif event == 'AT_WAITING_AREA':
            info = (
                f'Robot ({robot_id}) bekleme noktasına ({current_node}) vardı. '
                'Yarışma senaryosu başarıyla tamamlandı!'
            )
            self.publish_log(info)
            return {
                'accepted': True,
                'command': 'MISSION_COMPLETED_ACK',
                'pickup_target': self.assigned_pickup,
                'dropoff_target': self.assigned_dropoff,
                'door_open': False,
                'message': info,
            }

        else:
            info = f'Bilinmeyen PLC olayı: {event_type}'
            self.publish_log(info)
            return {
                'accepted': False,
                'command': 'ERROR_UNKNOWN_EVENT',
                'pickup_target': self.assigned_pickup,
                'dropoff_target': self.assigned_dropoff,
                'door_open': self.door_is_open,
                'message': info,
            }

    def handle_plc_service(self, request: PlcCommand.Request, response: PlcCommand.Response):
        res = self.process_event(
            request.robot_id, request.event_type, request.current_node, request.payload)
        response.accepted = res['accepted']
        response.command = res['command']
        response.pickup_target = res['pickup_target']
        response.dropoff_target = res['dropoff_target']
        response.door_open = res['door_open']
        response.message = res['message']
        return response

    def run_tcp_server(self):
        srv = None
        try:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.settimeout(1.0)
            srv.bind((self.tcp_host, self.tcp_port))
            srv.listen(5)
            while rclpy.ok():
                try:
                    conn, _ = srv.accept()
                except socket.timeout:
                    continue
                with conn:
                    data = conn.recv(4096).decode('utf-8').strip()
                    if not data:
                        continue
                    try:
                        req = json.loads(data)
                        res = self.process_event(
                            req.get('robot_id', 'FORKLIFT_01'),
                            req.get('event_type', ''),
                            req.get('current_node', ''),
                            req.get('payload', '')
                        )
                    except Exception as exc:
                        res = {'accepted': False, 'command': 'JSON_ERR', 'message': str(exc)}
                    conn.sendall((json.dumps(res) + '\n').encode('utf-8'))
        except Exception as exc:
            self.get_logger().warn(f'TCP PLC soket sunucusu uyarısı: {exc}')
        finally:
            if srv is not None:
                try:
                    srv.close()
                except Exception:
                    pass


def main(args=None):
    rclpy.init(args=args)
    node = PlcServerSimNode()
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

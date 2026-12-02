#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
Madde 3.1.1-2 & 10: Kullanıcı Arayüzü (GUI), Rota Tanımlama, Durum İzleme ve
Anahtar Korumalı Uzaktan Manuel Kontrol Paneli
"""

import math
import os
import threading
import tkinter as tk
from tkinter import ttk, messagebox
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float64MultiArray, String
from geometry_msgs.msg import Twist
from forklift_interfaces.msg import RobotStatus
from forklift_interfaces.srv import SetRoute


class OperatorGuiNode(Node):
    def __init__(self):
        super().__init__('operator_gui_node')

        self.latest_status = RobotStatus()
        self.plc_logs = []

        self.sub_status = self.create_subscription(
            RobotStatus, '/robot/status', self.status_cb, 10)
        self.sub_plc_log = self.create_subscription(
            String, '/plc/log', self.plc_log_cb, 20)

        self.pub_mode_switch = self.create_publisher(Bool, '/hardware/mode_switch', 10)
        self.pub_estop = self.create_publisher(Bool, '/hardware/emergency_stop', 10)
        self.pub_manual_vel = self.create_publisher(Twist, '/gui/manual_cmd_vel', 10)
        self.pub_fork = self.create_publisher(Float64MultiArray, '/fork_lift_controller/commands', 10)
        self.pub_start = self.create_publisher(Bool, '/gui/start_mission', 10)
        self.pub_battery = self.create_publisher(Float32, '/gui/set_battery', 10)
        self.cli_set_route = self.create_client(SetRoute, '/mission/set_route')

        self.get_logger().info('TEKNOFEST 2026 Otonom Forklift Kullanıcı Arayüzü (GUI) Düğümü Başlatıldı.')

    def status_cb(self, msg: RobotStatus):
        self.latest_status = msg

    def plc_log_cb(self, msg: String):
        self.plc_logs.append(msg.data)
        if len(self.plc_logs) > 50:
            self.plc_logs = self.plc_logs[-50:]

    def set_mode_switch(self, manual_active: bool):
        msg = Bool()
        msg.data = bool(manual_active)
        self.pub_mode_switch.publish(msg)

    def set_estop(self, active: bool):
        msg = Bool()
        msg.data = bool(active)
        self.pub_estop.publish(msg)

    def send_manual_twist(self, vx: float, wz: float):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.pub_manual_vel.publish(t)

    def send_fork_pos(self, pos_m: float):
        msg = Float64MultiArray()
        msg.data = [float(pos_m)]
        self.pub_fork.publish(msg)

    def trigger_low_battery_test(self):
        msg = Float32()
        msg.data = 18.0
        self.pub_battery.publish(msg)

    def trigger_start_mission(self):
        msg = Bool()
        msg.data = True
        self.pub_start.publish(msg)


class ForkliftDashboardApp:
    def __init__(self, ros_node: OperatorGuiNode):
        self.node = ros_node
        self.root = tk.Tk()
        self.root.title('TEKNOFEST 2026 - Sanayide Robotik Uygulamalar | Otonom Forklift Kontrol Arayüzü')
        self.root.geometry('1080x760')
        self.root.configure(bg='#1e222a')

        style = ttk.Style()
        style.theme_use('clam')

        # Üst Başlık
        header = tk.Label(
            self.root,
            text='TEKNOFEST 2026 OTONOM FORKLİFT KULLANICI VE GÖREV ARAYÜZÜ (Madde 3.1.1-10)',
            bg='#0f4c81', fg='white', font=('Arial', 13, 'bold'), pady=8
        )
        header.pack(fill=tk.X)

        main_frame = tk.Frame(self.root, bg='#1e222a')
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=8)

        # Sol Sütun: Robot Durumu, Görev Bilgisi, QR Kod Bilgisi
        left_col = tk.Frame(main_frame, bg='#1e222a')
        left_col.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)

        # 1) Robot Durum Bilgisi (8 Zorunlu Durum a..h)
        state_box = tk.LabelFrame(
            left_col, text='1. Forklift Otonom Mobil Robot Durum Bilgisi (Madde 10 a-h)',
            bg='#282c34', fg='#61afef', font=('Arial', 10, 'bold'), padx=8, pady=6
        )
        state_box.pack(fill=tk.X, pady=4)

        self.lbl_state = tk.Label(
            state_box, text='a) Göreve hazır bekleme durumu (idle)',
            bg='#282c34', fg='#98c379', font=('Arial', 12, 'bold'), anchor='w'
        )
        self.lbl_state.pack(fill=tk.X)

        self.lbl_metrics = tk.Label(
            state_box,
            text='Bulunduğu Düğüm: START | Batarya: %100.0 | Yük Durumu: YÜKSÜZ | Süre: 0.0 sn',
            bg='#282c34', fg='white', font=('Arial', 10), anchor='w'
        )
        self.lbl_metrics.pack(fill=tk.X, pady=2)

        self.lbl_tolerances = tk.Label(
            state_box,
            text='Rota Sapması: 0.0 cm (Limit: <=10 cm) | Hedef Konum Hatası: 0.0 cm (Limit: +/-7.5 cm) | Yön: 0.0° (Limit: +/-5°)',
            bg='#282c34', fg='#e5c07b', font=('Arial', 9), anchor='w'
        )
        self.lbl_tolerances.pack(fill=tk.X)

        # 2) Görev ve Rota Tanımlama Bilgisi
        task_box = tk.LabelFrame(
            left_col, text='2. Görev Durum Bilgisi ve Rota Tanımlama (Madde 2 & 10)',
            bg='#282c34', fg='#61afef', font=('Arial', 10, 'bold'), padx=8, pady=6
        )
        task_box.pack(fill=tk.X, pady=4)

        self.lbl_task = tk.Label(
            task_box, text='Atanan Alma Noktası: - | Atanan Bırakma Noktası: -',
            bg='#282c34', fg='white', font=('Arial', 10, 'bold'), anchor='w'
        )
        self.lbl_task.pack(fill=tk.X)

        self.lbl_route = tk.Label(
            task_box, text='Aktif Optimize Rota: START',
            bg='#282c34', fg='#56b6c2', font=('Arial', 9), anchor='w', wraplength=500
        )
        self.lbl_route.pack(fill=tk.X, pady=2)

        route_entry_frame = tk.Frame(task_box, bg='#282c34')
        route_entry_frame.pack(fill=tk.X, pady=4)
        tk.Label(route_entry_frame, text='Rota Düğümleri (virgülle):', bg='#282c34', fg='white').pack(side=tk.LEFT)
        self.ent_route = tk.Entry(route_entry_frame, width=32)
        self.ent_route.insert(0, 'START,q1,D1,q2,A1,q5,q6,D4,q8,B2')
        self.ent_route.pack(side=tk.LEFT, padx=5)
        tk.Button(
            route_entry_frame, text='Rota Tanımla', bg='#61afef', fg='black',
            command=self.on_define_route
        ).pack(side=tk.LEFT, padx=3)

        # 3) Okunan QR Kod ve Kamera 3B Konum Bilgisi
        qr_box = tk.LabelFrame(
            left_col, text='3. Okunan QR Kod ve Kameraya Göre 3B Konum Bilgisi (Madde 5 & 10)',
            bg='#282c34', fg='#61afef', font=('Arial', 10, 'bold'), padx=8, pady=6
        )
        qr_box.pack(fill=tk.X, pady=4)

        self.lbl_qr = tk.Label(
            qr_box, text='Son Okunan QR Kod: YOK',
            bg='#282c34', fg='#c678dd', font=('Arial', 11, 'bold'), anchor='w'
        )
        self.lbl_qr.pack(fill=tk.X)

        self.lbl_qr_pose = tk.Label(
            qr_box, text='Kamera Çerçevesinde Konum (bottom_camera_optical_frame): X=0.000 m, Y=0.000 m, Z=0.000 m, Yaw=0.0°',
            bg='#282c34', fg='white', font=('Arial', 9), anchor='w'
        )
        self.lbl_qr_pose.pack(fill=tk.X)

        # 4) Fabrika Otomasyon Sistemi (PLC) Haberleşme Durumu ve Mesajlar
        plc_box = tk.LabelFrame(
            left_col, text='4. Fabrika Otomasyon Sistemi (PLC) Haberleşme Durumu ve Mesaj Geçmişi (Madde 3, 9, 10)',
            bg='#282c34', fg='#61afef', font=('Arial', 10, 'bold'), padx=8, pady=6
        )
        plc_box.pack(fill=tk.BOTH, expand=True, pady=4)

        self.lbl_plc_status = tk.Label(
            plc_box, text='PLC Bağlantı Durumu: BAĞLANTI BEKLENİYOR',
            bg='#282c34', fg='#e5c07b', font=('Arial', 10, 'bold'), anchor='w'
        )
        self.lbl_plc_status.pack(fill=tk.X)

        self.lbl_plc_txrx = tk.Label(
            plc_box, text='Son Gönderilen (TX): - | Son Alınan (RX): -',
            bg='#282c34', fg='white', font=('Arial', 9), anchor='w', wraplength=520
        )
        self.lbl_plc_txrx.pack(fill=tk.X, pady=2)

        self.txt_plc_log = tk.Text(plc_box, height=8, bg='#181a1f', fg='#98c379', font=('Consolas', 9))
        self.txt_plc_log.pack(fill=tk.BOTH, expand=True, pady=3)

        # Sağ Sütun: Robot Üzerindeki Anahtar, Acil Stop ve Uzaktan Manuel Kontrol
        right_col = tk.Frame(main_frame, bg='#1e222a', width=360)
        right_col.pack(side=tk.RIGHT, fill=tk.Y, padx=5)

        sw_box = tk.LabelFrame(
            right_col, text='5. Robot Üzerindeki Mod Anahtarı & Acil Stop',
            bg='#282c34', fg='#e06c75', font=('Arial', 10, 'bold'), padx=10, pady=8
        )
        sw_box.pack(fill=tk.X, pady=4)

        self.manual_var = tk.BooleanVar(value=False)
        self.chk_switch = tk.Checkbutton(
            sw_box,
            text='Robot Üzerindeki Anahtar: MANUEL Konuma Getir\n(İşaretli değilken OTOMATİK moddadır ve manuel kilitlidir)',
            variable=self.manual_var, command=self.on_switch_toggled,
            bg='#282c34', fg='white', selectcolor='#1e222a', font=('Arial', 9, 'bold'), justify=tk.LEFT
        )
        self.chk_switch.pack(fill=tk.X, pady=4)

        btn_estop_frame = tk.Frame(sw_box, bg='#282c34')
        btn_estop_frame.pack(fill=tk.X, pady=4)
        tk.Button(
            btn_estop_frame, text='ACİL STOP (E-STOP BAS)', bg='#e06c75', fg='white',
            font=('Arial', 10, 'bold'), command=lambda: self.node.set_estop(True)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        tk.Button(
            btn_estop_frame, text='Acil Stop Sıfırla', bg='#98c379', fg='black',
            font=('Arial', 9, 'bold'), command=lambda: self.node.set_estop(False)
        ).pack(side=tk.LEFT, padx=2)

        # Uzaktan Manuel Kontrol Paneli (Sadece Anahtar MANUEL İken Aktif!)
        ctrl_box = tk.LabelFrame(
            right_col, text='6. Uzaktan Manuel Kontrol Paneli (Madde 10)',
            bg='#282c34', fg='#61afef', font=('Arial', 10, 'bold'), padx=10, pady=8
        )
        ctrl_box.pack(fill=tk.X, pady=4)

        self.manual_buttons = []
        grid_f = tk.Frame(ctrl_box, bg='#282c34')
        grid_f.pack(pady=4)

        b_fwd = tk.Button(grid_f, text='İleri (+X)', width=11, command=lambda: self.node.send_manual_twist(0.25, 0.0))
        b_fwd.grid(row=0, column=1, pady=2)
        b_left = tk.Button(grid_f, text='Sola Dön', width=11, command=lambda: self.node.send_manual_twist(0.0, 0.45))
        b_left.grid(row=1, column=0, padx=2)
        b_stop = tk.Button(grid_f, text='DUR', width=11, bg='#e5c07b', command=lambda: self.node.send_manual_twist(0.0, 0.0))
        b_stop.grid(row=1, column=1, padx=2)
        b_right = tk.Button(grid_f, text='Sağa Dön', width=11, command=lambda: self.node.send_manual_twist(0.0, -0.45))
        b_right.grid(row=1, column=2, padx=2)
        b_rev = tk.Button(grid_f, text='Çatal Yönü (-X)', width=11, command=lambda: self.node.send_manual_twist(-0.20, 0.0))
        b_rev.grid(row=2, column=1, pady=2)

        b_up = tk.Button(grid_f, text='Çatal Kaldır', width=11, command=lambda: self.node.send_fork_pos(0.15))
        b_up.grid(row=3, column=0, pady=6)
        b_dn = tk.Button(grid_f, text='Çatal İndir', width=11, command=lambda: self.node.send_fork_pos(0.0))
        b_dn.grid(row=3, column=2, pady=6)

        self.manual_buttons = [b_fwd, b_left, b_stop, b_right, b_rev, b_up, b_dn]
        self.update_manual_buttons_state(False)

        # Senaryo ve Ekstra Puan Test Kontrolleri
        sim_box = tk.LabelFrame(
            right_col, text='7. Otonom Görev & Otomatik Şarj Testi (+5 Puan)',
            bg='#282c34', fg='#98c379', font=('Arial', 10, 'bold'), padx=10, pady=8
        )
        sim_box.pack(fill=tk.X, pady=4)

        tk.Button(
            sim_box, text='Otonom Görevi Başlat / Yeniden Tetikle', bg='#98c379', fg='black',
            font=('Arial', 9, 'bold'), command=self.node.trigger_start_mission
        ).pack(fill=tk.X, pady=3)

        tk.Button(
            sim_box, text='Bataryayı %18\'e Düşür (Otomatik Şarj Testi)', bg='#d19a66', fg='black',
            font=('Arial', 9, 'bold'), command=self.node.trigger_low_battery_test
        ).pack(fill=tk.X, pady=3)

        self.last_log_count = 0
        self.refresh_ui()

    def update_manual_buttons_state(self, enabled: bool):
        st = tk.NORMAL if enabled else tk.DISABLED
        for b in self.manual_buttons:
            b.configure(state=st)

    def on_switch_toggled(self):
        is_manual = self.manual_var.get()
        self.node.set_mode_switch(is_manual)
        self.update_manual_buttons_state(is_manual)

    def on_define_route(self):
        raw = self.ent_route.get().strip()
        wps = [w.strip() for w in raw.split(',') if w.strip()]
        if len(wps) < 2:
            messagebox.showwarning('Rota Uyarısı', 'En az 2 düğüm noktası giriniz.')
            return
        if not self.node.cli_set_route.service_is_ready():
            messagebox.showerror('Servis Hatası', '/mission/set_route servisi henüz hazır değil.')
            return
        req = SetRoute.Request()
        req.route_name = 'GUI_CUSTOM_ROUTE'
        req.waypoint_ids = wps
        fut = self.node.cli_set_route.call_async(req)
        fut.add_done_callback(
            lambda f: self.root.after(0, lambda: messagebox.showinfo('Rota Tanımlama', f.result().message))
        )

    def refresh_ui(self):
        st = self.node.latest_status
        self.lbl_state.configure(text=st.state_name if st.state_name else 'a) Göreve hazır bekleme durumu (idle)')

        load_txt = 'YÜKLÜ (Yük Hareket Yönünün Tersinde)' if st.is_loaded else 'YÜKSÜZ'
        obs_txt = ' | [ENGEL ALGILANDI - GÜVENLİ DURUŞ]' if st.obstacle_detected else ''
        self.lbl_metrics.configure(
            text=f'Düğüm: {st.current_node or "START"} | Batarya: %{st.battery_percentage:.1f} | '
                 f'Yük: {load_txt} | Süre: {st.elapsed_time_sec:.1f} sn{obs_txt}'
        )

        self.lbl_tolerances.configure(
            text=f'Rota Sapması: {st.cross_track_error_m*100:.2f} cm (Limit: <=10 cm) | '
                 f'Hedef Konum Hatası: {st.goal_position_error_m*100:.2f} cm (Limit: +/-7.5 cm) | '
                 f'Yön Hatası: {st.goal_heading_error_deg:.2f}° (Limit: +/-5°)'
        )

        self.lbl_task.configure(
            text=f'Atanan Alma Noktası (Ax): {st.current_pickup_target or "-"} | '
                 f'Atanan Bırakma Noktası (By): {st.current_dropoff_target or "-"}'
        )
        route_str = ' -> '.join(st.active_route) if st.active_route else 'START'
        self.lbl_route.configure(text=f'Aktif Optimize Rota: {route_str}')

        p = st.last_qr_pose_in_camera.position
        q = st.last_qr_pose_in_camera.orientation
        yaw_deg = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.lbl_qr.configure(text=f'Son Okunan QR Kod: {st.last_qr_id or "YOK"}')
        self.lbl_qr_pose.configure(
            text=f'Kamera Çerçevesinde 3B Konum: X={p.x:.3f} m, Y={p.y:.3f} m, Z={p.z:.3f} m, Yaw={yaw_deg:.1f}°'
        )

        plc_txt = 'BAĞLI (Saha Wi-Fi Ağı / Endüstriyel PLC Aktif)' if st.plc_connected else 'BAĞLANTI BEKLENİYOR'
        self.lbl_plc_status.configure(text=f'PLC Bağlantı Durumu: {plc_txt}')
        self.lbl_plc_txrx.configure(text=f'Son TX: {st.last_plc_tx} | Son RX: {st.last_plc_rx}')

        if len(self.node.plc_logs) != self.last_log_count:
            self.txt_plc_log.delete('1.0', tk.END)
            self.txt_plc_log.insert(tk.END, '\n'.join(self.node.plc_logs))
            self.txt_plc_log.see(tk.END)
            self.last_log_count = len(self.node.plc_logs)

        self.root.after(200, self.refresh_ui)

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = OperatorGuiNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        if os.environ.get('DISPLAY') or os.name == 'nt':
            app = ForkliftDashboardApp(node)
            app.run()
        else:
            node.get_logger().info('DISPLAY bulunamadı, GUI düğümü headless izleme modunda çalışıyor.')
            spin_thread.join()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

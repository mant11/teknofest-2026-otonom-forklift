#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Ayrı Ekran / Laptop-Tablet Uyumlu Canlı Harita, RFID, Engel Bildirimi ve Kontrol Paneli

Özellikler:
- Yerel HTTP sunucusu (http://localhost:8085 ve yerel ağ IP'si) üzerinden ayrı bir
  tarayıcı penceresinde veya laptop/tablette Gazebo Fortress ile yan yana çalışır.
- Canlı 2B LiDAR haritası (/map), A-B-C-D istasyonları, robot izi, aktif rota,
  canlı LiDAR taraması ve okundukça haritada beliren kalıcı RFID etiketleri.
- Anlık hız (m/s, rad/s, tekerlek), aktif ve toplam görev süresi, elektriksel değerler
  (batarya %, voltaj V, akım A, güç W), 15 sn engel sayacı + sesli/görsel ikaz,
  ön kameradan fotoğraflı "Engel Bildirimi" akışı ve ceza puanı kayıtları.
"""

import base64
import json
import math
import os
import socket
import subprocess
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool, Float32, Float64, String
from forklift_interfaces.msg import RobotStatus


def euler_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def get_lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return '127.0.0.1'


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Otonom Forklift — Canlı Harita, RFID ve İzleme Paneli</title>
<style>
  :root {
    --bg: #0d121a;
    --panel: #151c27;
    --panel2: #1c2635;
    --border: #2a384d;
    --text: #e6edf7;
    --muted: #8ea0b8;
    --blue: #38bdf8;
    --green: #22c55e;
    --amber: #f59e0b;
    --red: #ef4444;
    --magenta: #e879f9;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    height: 100vh;
    display: flex;
    flex-direction: column;
    overflow: hidden;
  }
  header {
    background: linear-gradient(90deg, #0d3559, #152238);
    border-bottom: 1px solid var(--border);
    padding: 8px 14px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    flex-wrap: wrap;
  }
  .brand { font-weight: 700; font-size: 14.5px; }
  .brand span { color: var(--blue); }
  .badges { display: flex; gap: 7px; align-items: center; flex-wrap: wrap; }
  .badge {
    padding: 4px 9px;
    border-radius: 999px;
    font-size: 11.5px;
    font-weight: 600;
    background: var(--panel2);
    border: 1px solid var(--border);
  }
  .badge.ok { background: rgba(34,197,94,0.16); color: #86efac; border-color: rgba(34,197,94,0.45); }
  .badge.warn { background: rgba(245,158,11,0.18); color: #fcd34d; border-color: rgba(245,158,11,0.5); }
  .badge.err { background: rgba(239,68,68,0.22); color: #fca5a5; border-color: rgba(239,68,68,0.65); }

  main {
    flex: 1;
    display: grid;
    grid-template-columns: minmax(420px, 1.35fr) minmax(380px, 1fr);
    gap: 10px;
    padding: 10px;
    min-height: 0;
  }
  @media (max-width: 1020px) {
    body { height: auto; overflow: auto; }
    main { grid-template-columns: 1fr; }
    .map-wrap { height: 54vh; }
  }
  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    display: flex;
    flex-direction: column;
    min-height: 0;
    overflow: hidden;
  }
  .card-hdr {
    padding: 7px 11px;
    border-bottom: 1px solid var(--border);
    background: var(--panel2);
    font-size: 11.5px;
    font-weight: 700;
    color: var(--blue);
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
  }
  .map-wrap { position: relative; flex: 1; background: #090e15; min-height: 360px; }
  canvas#mapCanvas { width: 100%; height: 100%; display: block; }
  .map-tools { display: flex; gap: 8px; font-size: 11px; color: var(--text); font-weight: 500; }
  .map-tools label { display: flex; align-items: center; gap: 3px; cursor: pointer; }
  .map-legend {
    position: absolute; bottom: 8px; left: 8px;
    background: rgba(13,18,26,0.88); border: 1px solid var(--border);
    border-radius: 8px; padding: 5px 9px; font-size: 10.5px;
    display: flex; gap: 9px; flex-wrap: wrap; pointer-events: none;
  }
  .dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }

  .right-col { display: flex; flex-direction: column; gap: 8px; min-height: 0; overflow-y: auto; padding-right: 2px; }
  .kpi-row { display: grid; grid-template-columns: repeat(4, 1fr); gap: 7px; padding: 8px; }
  .kpi {
    background: var(--panel2); border: 1px solid var(--border);
    border-radius: 8px; padding: 7px 6px; text-align: center;
  }
  .kpi .lbl { font-size: 10px; color: var(--muted); }
  .kpi .val { font-size: 16.5px; font-weight: 700; margin-top: 2px; font-variant-numeric: tabular-nums; }
  .kpi .sub { font-size: 10px; color: var(--muted); }

  .warn-banner {
    display: none;
    background: rgba(239,68,68,0.22);
    border: 1px solid #ef4444;
    color: #fecaca;
    padding: 7px 11px;
    border-radius: 8px;
    font-size: 12.5px;
    font-weight: 700;
    align-items: center;
    justify-content: space-between;
  }
  .warn-banner.show { display: flex; }

  .body-pad { padding: 8px 10px; display: flex; flex-direction: column; gap: 7px; font-size: 12px; }
  .state-banner {
    font-size: 13px; font-weight: 700; padding: 6px 9px; border-radius: 7px;
    background: rgba(56,189,248,0.12); border-left: 4px solid var(--blue);
  }
  .kv-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 5px 12px; font-size: 11.5px; }
  .kv { display: flex; justify-content: space-between; border-bottom: 1px dashed rgba(255,255,255,0.07); padding-bottom: 2px; }
  .kv span:first-child { color: var(--muted); }
  .kv span:last-child { font-weight: 600; font-variant-numeric: tabular-nums; }

  .alert-list { display: flex; flex-direction: column; gap: 8px; max-height: 195px; overflow-y: auto; }
  .alert-item {
    display: grid; grid-template-columns: 120px 1fr; gap: 8px;
    background: var(--panel2); border: 1px solid rgba(245,158,11,0.45);
    border-radius: 8px; padding: 6px;
  }
  .alert-item img { width: 120px; height: 84px; object-fit: cover; border-radius: 5px; background: #000; }
  .alert-meta { font-size: 11px; display: flex; flex-direction: column; justify-content: center; gap: 3px; }

  table.tbl { width: 100%; border-collapse: collapse; font-size: 11px; }
  table.tbl th, table.tbl td { text-align: left; padding: 4px 5px; border-bottom: 1px solid rgba(255,255,255,0.07); }
  table.tbl th { color: var(--muted); }
  .scroll-sm { max-height: 130px; overflow-y: auto; }

  .btn-row { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; }
  input.txt {
    flex: 1; min-width: 115px; background: #0c121b; border: 1px solid var(--border);
    color: var(--text); border-radius: 6px; padding: 5px 8px; font-size: 12px;
  }
  button {
    border: 1px solid var(--border); background: var(--panel2); color: var(--text);
    padding: 5px 9px; border-radius: 6px; font-size: 11.5px; font-weight: 600; cursor: pointer;
    transition: all 0.12s ease;
  }
  button:hover { opacity: 0.88; }
  button:disabled { opacity: 0.35; cursor: not-allowed; }
  button.primary { background: #0284c7; border-color: #38bdf8; }
  button.success { background: #15803d; border-color: #22c55e; }
  button.danger { background: #b91c1c; border-color: #ef4444; }
  button.warn { background: #b45309; border-color: #f59e0b; }
  button.magenta { background: #86198f; border-color: #e879f9; }

  .rec-strip {
    border-top: 1px solid var(--border);
    background: #101723;
    padding: 6px 10px;
    display: flex;
    flex-direction: column;
    gap: 5px;
    max-height: 112px;
    overflow-y: auto;
  }
  .rec-strip-hdr {
    display: flex;
    justify-content: space-between;
    align-items: center;
    font-size: 11px;
    font-weight: 700;
    color: var(--blue);
  }
  .rec-chips {
    display: flex;
    flex-wrap: wrap;
    gap: 5px;
  }
  .rec-chip {
    background: var(--panel2);
    border: 1px solid rgba(56,189,248,0.4);
    color: var(--text);
    border-radius: 6px;
    padding: 4px 8px;
    font-size: 10.5px;
    font-weight: 600;
    cursor: pointer;
  }
  .rec-chip:hover { background: #0c4a6e; border-color: #38bdf8; }
  .rec-chip.active { background: #0369a1; border-color: #7dd3fc; color: #fff; }
  .rec-modal {
    display: none;
    position: absolute;
    inset: 10px;
    z-index: 25;
    background: rgba(9,14,21,0.96);
    border: 1px solid #38bdf8;
    border-radius: 10px;
    padding: 10px;
    flex-direction: column;
    gap: 8px;
  }
  .rec-modal.show { display: flex; }
  .rec-modal-hdr {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    font-size: 12px;
    font-weight: 700;
    color: #38bdf8;
  }
  .rec-modal video {
    width: 100%;
    flex: 1;
    min-height: 180px;
    max-height: 100%;
    background: #000;
    border-radius: 6px;
    object-fit: contain;
  }
  .rec-modal-meta {
    font-size: 11.5px;
    color: #cbd5e1;
    display: flex;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 8px;
  }
</style>
</head>
<body>
<header>
  <div class="brand">Otonom Forklift — <span>Canlı Harita, RFID, Engel Bildirimi ve Kontrol Paneli</span></div>
  <div class="badges">
    <span id="bConn" class="badge warn">Bağlanıyor</span>
    <span id="bDoor" class="badge">Kapı: Kapalı</span>
    <span id="bObs" class="badge ok">Engel: Yok</span>
    <span id="bEstop" class="badge ok">Acil Durdurma: Normal</span>
    <span id="bPen" class="badge ok">Ceza: 0 Puan</span>
    <span id="bBatt" class="badge ok">Batarya: %100</span>
  </div>
</header>

<main>
  <!-- SOL: CANLI HARİTA -->
  <section class="card">
    <div class="card-hdr">
      <span>Canlı Harita, Rastgele A-F İstasyonları ve RFID İşaretçileri</span>
      <div class="map-tools">
        <label><input type="checkbox" id="chkMap" checked> Harita</label>
        <label><input type="checkbox" id="chkScan" checked> LiDAR</label>
        <label><input type="checkbox" id="chkTrail" checked> İz</label>
        <label><input type="checkbox" id="chkOverlay" checked> İstasyonlar</label>
        <label><input type="checkbox" id="chkRfid" checked> RFID</label>
        <label><input type="checkbox" id="chkSound" checked> İkaz Sesi</label>
      </div>
    </div>
    <div class="map-wrap">
      <canvas id="mapCanvas"></canvas>
      <div class="map-legend">
        <span><i class="dot" style="background:#f97316"></i>Forklift &amp; İz</span>
        <span><i class="dot" style="background:#38bdf8"></i>Aktif Rota</span>
        <span><i class="dot" style="background:#4ade80"></i>LiDAR</span>
        <span><i class="dot" style="background:#e879f9"></i>İstasyon RFID</span>
        <span><i class="dot" style="background:#facc15"></i>Test RFID</span>
        <span><i class="dot" style="background:#ef4444"></i>Engel / Kapı</span>
      </div>
      <div id="recModal" class="rec-modal">
        <div class="rec-modal-hdr">
          <span id="recModalTitle">Görev Kayıt İzleme</span>
          <button class="danger" style="padding:3px 9px;font-size:11px" onclick="closeRecPlayer()">Kapat ×</button>
        </div>
        <video id="recVideoEl" controls playsinline preload="metadata"></video>
        <div class="rec-modal-meta" id="recModalMeta">-</div>
      </div>
    </div>
    <div class="rec-strip">
      <div class="rec-strip-hdr">
        <span>Görev Analiz Kayıtları — Yanaşma / Yük Alma / Bırakma (Tıkla İzle)</span>
        <span id="recCount" style="color:#94a3b8;font-weight:500">0 kayıt</span>
      </div>
      <div id="recChips" class="rec-chips">
        <span style="font-size:11px;color:#64748b">Henüz görev kaydı bulunmuyor.</span>
      </div>
    </div>
  </section>

  <!-- SAĞ: TELEMETRİ, ELEKTRİK, ENGEL BİLDİRİMİ, RFID, CEZA VE KONTROL -->
  <section class="right-col">
    <div id="warnBanner" class="warn-banner">
      <span id="warnText">ENGEL İKAZI: Araç bekliyor...</span>
      <span id="warnCountdown">15.0 sn</span>
    </div>

    <!-- HIZ & SÜRE -->
    <div class="card">
      <div class="card-hdr">
        <span>Hız ve Görev Süreleri</span>
        <span id="poseText" style="color:#cbd5e1;font-weight:500">X:0.00 m  Y:0.00 m  Yön:0°</span>
      </div>
      <div class="kpi-row">
        <div class="kpi"><div class="lbl">Doğrusal Hız</div><div class="val" id="vLin">0.00</div><div class="sub">m/s</div></div>
        <div class="kpi"><div class="lbl">Açısal Hız</div><div class="val" id="vAng">0.00</div><div class="sub">rad/s</div></div>
        <div class="kpi"><div class="lbl">Aktif Görev</div><div class="val" id="tActive" style="color:#38bdf8">00:00</div><div class="sub">dk:sn</div></div>
        <div class="kpi"><div class="lbl">Toplam Süre</div><div class="val" id="tTotal" style="color:#4ade80">00:00</div><div class="sub">oturum</div></div>
      </div>
    </div>

    <!-- ELEKTRİKSEL DEĞERLER -->
    <div class="card">
      <div class="card-hdr">
        <span>Elektriksel Değerler (48V Batarya Sistemi)</span>
        <span id="kvForkTop" style="color:#fcd34d">Çatal: 0.0 cm | Yüksüz</span>
      </div>
      <div class="kpi-row">
        <div class="kpi"><div class="lbl">Şarj Durumu</div><div class="val" id="eSoc" style="color:#4ade80">%100</div><div class="sub" id="eSocSub">LiFePO4</div></div>
        <div class="kpi"><div class="lbl">Voltaj</div><div class="val" id="eVolt">52.0</div><div class="sub">V</div></div>
        <div class="kpi"><div class="lbl">Çekilen Akım</div><div class="val" id="eCurr" style="color:#fbbf24">2.4</div><div class="sub">A</div></div>
        <div class="kpi"><div class="lbl">Anlık Güç</div><div class="val" id="ePow">125</div><div class="sub">W</div></div>
      </div>
    </div>

    <!-- GÖREV DURUMU VE CEZA PUANI -->
    <div class="card">
      <div class="card-hdr">
        <span>Görev Durumu ve Ceza Denetimi</span>
        <span id="taskBadge" style="color:#fcd34d">Görev: -</span>
      </div>
      <div class="body-pad">
        <div class="state-banner" id="stateBanner">Göreve hazır bekleme</div>
        <div class="kv-grid">
          <div class="kv"><span>Düğüm / Son QR</span><span id="kvNode">BAŞLANGIÇ / YOK</span></div>
          <div class="kv"><span>Engel Mesafesi</span><span id="kvObsDist">15.00 m</span></div>
          <div class="kv"><span>Rota Sapması</span><span id="kvCte">0.00 cm</span></div>
          <div class="kv"><span>Hedef Hatası</span><span id="kvGoal">0.0 cm / 0.0°</span></div>
          <div class="kv"><span>Tekerlek (Sol/Sağ)</span><span id="kvWheels">0.0 / 0.0 rad/s</span></div>
          <div class="kv"><span>Ceza Puanı</span><span id="kvPenalty" style="color:#4ade80">0 puan (Temiz)</span></div>
        </div>
        <div style="font-size:11px;color:#94a3b8" id="plcLast">Durum: Hazır</div>
        <div style="font-size:11px;color:#7dd3fc;background:rgba(56,189,248,0.08);border:1px solid rgba(56,189,248,0.25);border-radius:6px;padding:5px 7px" id="rfLayoutBox">Gizli A-F Keşif (0/6): L1=? L2=? L3=? | R1=? R2=? R3=?</div>
        <div style="font-size:11px;color:#f0abfc;background:rgba(232,121,249,0.08);border:1px solid rgba(232,121,249,0.28);border-radius:6px;padding:5px 7px" id="rfDecisionBox">Dinamik RF Kararı: Boş keşif taraması bekleniyor...</div>
      </div>
    </div>

    <!-- ENGEL BİLDİRİMİ (FOTOĞRAF + KONUM) -->
    <div class="card">
      <div class="card-hdr">
        <span>Engel Bildirimleri (Ön Kamera + Konum)</span>
        <span id="alertCount" style="color:#fbbf24">0 bildirim</span>
      </div>
      <div class="body-pad">
        <div class="alert-list" id="alertList">
          <div style="color:#64748b;font-size:11.5px">Henüz engel bildirimi oluşmadı.</div>
        </div>
      </div>
    </div>

    <!-- RFID ETİKETLERİ -->
    <div class="card">
      <div class="card-hdr">
        <span>Okunan İstasyon RFID Etiketleri</span>
        <span id="rfidCount" style="color:#e879f9">0 etiket</span>
      </div>
      <div class="body-pad">
        <div class="btn-row">
          <input class="txt" type="text" id="rfidInput" value="RFID-TEST-01" placeholder="Etiket ID">
          <button class="magenta" onclick="sendRfidTest()">RFID Oku</button>
          <button onclick="sendObsTest('spawn')">Öne Engel Ekle</button>
          <button onclick="sendObsTest('remove')">Son Engeli Kaldır</button>
        </div>
        <div id="activeObsList" class="btn-row" style="font-size:11px;color:#94a3b8">Aktif test engeli yok.</div>
        <div class="scroll-sm">
          <table class="tbl">
            <thead>
              <tr><th>Etiket</th><th>İstasyon</th><th>Konum (X,Y)</th><th>Özellik</th><th>Saat</th></tr>
            </thead>
            <tbody id="rfidTbody">
              <tr><td colspan="5" style="color:#64748b">Henüz RFID okunmadı.</td></tr>
            </tbody>
          </table>
        </div>
      </div>
    </div>

    <!-- KONTROL ÇUBUĞU -->
    <div class="card">
      <div class="card-hdr">
        <span>Kontrol ve Test Komutları</span>
        <span id="modeLbl" style="color:#86efac">Mod: Otomatik</span>
      </div>
      <div class="body-pad">
        <div class="btn-row">
          <button class="success" onclick="sendCtrl('start_mission')">Görevi Başlat</button>
          <button class="danger" onclick="sendCtrl('estop_on')">Acil Durdurma</button>
          <button class="primary" onclick="sendCtrl('estop_off')">Acil Durdurmayı Sıfırla</button>
          <button class="warn" id="btnMode" onclick="toggleMode()">Manuel Mod</button>
          <button onclick="sendCtrl('low_battery')">Batarya %18</button>
        </div>
        <div class="btn-row">
          <button class="mbtn" disabled onclick="sendManual(0.42,0)">İleri</button>
          <button class="mbtn" disabled onclick="sendManual(-0.32,0)">Geri</button>
          <button class="mbtn" disabled onclick="sendManual(0,0.78)">Sol</button>
          <button class="mbtn" disabled onclick="sendManual(0,-0.78)">Sağ</button>
          <button class="mbtn" disabled onclick="sendManual(0,0)">Dur</button>
          <button class="mbtn" disabled onclick="sendFork(0.15)">Çatal Kaldır</button>
          <button class="mbtn" disabled onclick="sendFork(0.0)">Çatal İndir</button>
        </div>
      </div>
    </div>
  </section>
</main>

<script>
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
let stateData = null;
let mapData = null;
let mapOffscreen = null;
let manualActive = false;
let lastBeepStamp = '';
let lastAlertCount = -1;
let audioCtx = null;

const ARENA = { minX: -7.6, maxX: 7.6, minY: -5.0, maxY: 5.0 };

function playWarningBeep() {
  if (!document.getElementById('chkSound').checked) return;
  try {
    if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
    const osc = audioCtx.createOscillator();
    const gain = audioCtx.createGain();
    osc.type = 'sine';
    osc.frequency.value = 880;
    gain.gain.value = 0.08;
    osc.connect(gain);
    gain.connect(audioCtx.destination);
    osc.start();
    osc.stop(audioCtx.currentTime + 0.16);
  } catch (e) {}
}

function fmtTime(sec) {
  const s = Math.max(0, Math.floor(sec || 0));
  return String(Math.floor(s / 60)).padStart(2, '0') + ':' + String(s % 60).padStart(2, '0');
}

function worldToCanvas(wx, wy, w, h) {
  const pad = 16;
  const scale = Math.min((w - 2 * pad) / (ARENA.maxX - ARENA.minX), (h - 2 * pad) / (ARENA.maxY - ARENA.minY));
  return {
    x: w / 2 + (wx - (ARENA.minX + ARENA.maxX) / 2) * scale,
    y: h / 2 - (wy - (ARENA.minY + ARENA.maxY) / 2) * scale,
    scale
  };
}

function buildMapImage(m) {
  if (!m || !m.width || !m.height || !m.data_b64) return;
  const raw = atob(m.data_b64);
  const off = document.createElement('canvas');
  off.width = m.width;
  off.height = m.height;
  const octx = off.getContext('2d');
  const img = octx.createImageData(m.width, m.height);
  const d = img.data;
  for (let gy = 0; gy < m.height; gy++) {
    const rf = m.height - 1 - gy;
    for (let gx = 0; gx < m.width; gx++) {
      const vb = raw.charCodeAt(gy * m.width + gx);
      const v = vb > 127 ? vb - 256 : vb;
      const idx = (rf * m.width + gx) * 4;
      if (v < 0) { d[idx]=14; d[idx+1]=22; d[idx+2]=34; d[idx+3]=255; }
      else if (v >= 55) { d[idx]=224; d[idx+1]=242; d[idx+2]=255; d[idx+3]=255; }
      else { d[idx]=42; d[idx+1]=58; d[idx+2]=80; d[idx+3]=255; }
    }
  }
  octx.putImageData(img, 0, 0);
  mapOffscreen = off;
}

function drawArenaOverlay(w, h) {
  const { scale } = worldToCanvas(0, 0, w, h);
  const rect = (x, y, rw, rh, fill, stroke, label) => {
    const p = worldToCanvas(x, y, w, h);
    const pw = rw * scale, ph = rh * scale;
    ctx.fillStyle = fill;
    ctx.fillRect(p.x - pw / 2, p.y - ph / 2, pw, ph);
    if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1.3; ctx.strokeRect(p.x - pw / 2, p.y - ph / 2, pw, ph); }
    if (label) { ctx.fillStyle = '#e2e8f0'; ctx.font = 'bold 11px sans-serif'; ctx.textAlign = 'center'; ctx.fillText(label, p.x, p.y + 4); }
  };

  ctx.strokeStyle = 'rgba(148,163,184,0.45)';
  ctx.lineWidth = 2;
  const tl = worldToCanvas(-7.0, 4.5, w, h);
  ctx.strokeRect(tl.x, tl.y, 14.0 * scale, 9.0 * scale);
  rect(0.0, 2.15, 0.30, 4.70, 'rgba(100,116,139,0.55)', null, '');
  rect(0.0, -3.15, 0.30, 2.70, 'rgba(100,116,139,0.55)', null, '');

  const doorPos = stateData ? (stateData.door_pos || 0.0) : 0.0;
  rect(0.0, -1.0 + doorPos, 0.14, 1.56, doorPos > 0.5 ? 'rgba(34,197,94,0.65)' : 'rgba(239,68,68,0.85)', '#fca5a5', '');

  rect(-5.2, -2.15, 1.3, 1.4, 'rgba(249,115,22,0.16)', 'rgba(249,115,22,0.65)', 'BAŞLANGIÇ');
  const isChargingNow = !!(stateData && stateData.electrical && stateData.electrical.charging);
  const isChargeDone = !!(stateData && stateData.electrical && stateData.electrical.charge_completed);
  rect(
    -6.15, -2.15, 0.55, 0.80,
    isChargingNow ? 'rgba(34,197,94,0.42)' : 'rgba(34,197,94,0.16)',
    isChargingNow ? '#4ade80' : 'rgba(34,197,94,0.6)',
    isChargingNow ? '⚡ŞARJ' : (isChargeDone ? '✓ŞARJ' : 'ŞARJ')
  );

  // 1.50 m renkli şeritler
  rect(-5.2, 1.75, 0.08, 1.50, 'rgba(56,189,248,0.55)', null, '');
  rect(-3.6, 1.75, 0.08, 1.50, 'rgba(56,189,248,0.55)', null, '');
  rect(-2.0, 1.75, 0.08, 1.50, 'rgba(56,189,248,0.55)', null, '');
  rect(4.45, 2.2, 1.50, 0.08, 'rgba(56,189,248,0.55)', null, '');
  rect(4.45, -1.0, 1.50, 0.08, 'rgba(56,189,248,0.55)', null, '');
  rect(4.45, -3.2, 1.50, 0.08, 'rgba(56,189,248,0.55)', null, '');

  // Gizli A-F istasyonları: RF okunmadan önce '?' görünür; okundukça harf ve dinamik eşleşme açığa çıkar
  const slotsMap = (stateData && stateData.station_layout && stateData.station_layout.slots) ? stateData.station_layout.slots : null;
  const matchedPairs = (stateData && stateData.rf_decision && stateData.rf_decision.matched_pairs) ? stateData.rf_decision.matched_pairs : {};
  const deliveredList = (stateData && stateData.rf_decision && stateData.rf_decision.delivered) ? stateData.rf_decision.delivered : [];

  const drawHiddenPad = (x, y, role) => {
    const p = worldToCanvas(x, y, w, h);
    const pw = 0.78 * scale, ph = 0.78 * scale;
    ctx.save();
    ctx.fillStyle = role === 'pickup' ? 'rgba(100,116,139,0.20)' : 'rgba(100,116,139,0.16)';
    ctx.fillRect(p.x - pw / 2, p.y - ph / 2, pw, ph);
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = 'rgba(148,163,184,0.72)';
    ctx.lineWidth = 1.4;
    ctx.strokeRect(p.x - pw / 2, p.y - ph / 2, pw, ph);
    ctx.setLineDash([]);
    ctx.fillStyle = '#cbd5e1';
    ctx.font = 'bold 13px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('?', p.x, p.y + 4);
    ctx.restore();
  };

  if (slotsMap) {
    ['L1', 'L2', 'L3', 'R1', 'R2', 'R3'].forEach(sk => {
      const sl = slotsMap[sk];
      if (!sl) return;
      if (!sl.revealed || !sl.station || sl.station === '?') {
        drawHiddenPad(sl.pad_x, sl.pad_y, sl.role);
        return;
      }
      const name = sl.station;
      if (sl.role === 'pickup') {
        const m = matchedPairs[name];
        const lbl = (m && m.target)
          ? `${name}→${m.target}`
          : (sl.match_code && sl.match_code !== '?' ? `${name}[${sl.match_code}]` : name);
        rect(sl.pad_x, sl.pad_y, 0.78, 0.78, 'rgba(59,130,246,0.26)', 'rgba(96,165,250,0.9)', lbl);
      } else {
        const isDel = deliveredList.includes(name);
        const lbl = isDel
          ? `${name} ✓`
          : (sl.match_code && sl.match_code !== '?' ? `${name}[${sl.match_code}]` : name);
        rect(
          sl.pad_x, sl.pad_y, 0.78, 0.78,
          isDel ? 'rgba(34,197,94,0.40)' : 'rgba(34,197,94,0.20)',
          'rgba(74,222,128,0.88)',
          lbl
        );
      }
    });
  } else {
    drawHiddenPad(-5.2, 3.28, 'pickup');
    drawHiddenPad(-3.6, 3.28, 'pickup');
    drawHiddenPad(-2.0, 3.28, 'pickup');
    drawHiddenPad(5.95, 2.2, 'dropoff');
    drawHiddenPad(5.95, -1.0, 'dropoff');
    drawHiddenPad(5.95, -3.2, 'dropoff');
  }
}

function renderCanvas() {
  const rect = canvas.parentElement.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(300, Math.floor(rect.width));
  const h = Math.max(260, Math.floor(rect.height));
  if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
    canvas.width = Math.floor(w * dpr);
    canvas.height = Math.floor(h * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#090e15';
  ctx.fillRect(0, 0, w, h);

  if (document.getElementById('chkMap').checked && mapOffscreen && mapData) {
    const tl = worldToCanvas(mapData.origin_x, mapData.origin_y + mapData.height * mapData.resolution, w, h);
    const br = worldToCanvas(mapData.origin_x + mapData.width * mapData.resolution, mapData.origin_y, w, h);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapOffscreen, tl.x, tl.y, br.x - tl.x, br.y - tl.y);
  }
  if (document.getElementById('chkOverlay').checked) drawArenaOverlay(w, h);
  if (!stateData) return;

  const { scale } = worldToCanvas(0, 0, w, h);

  if (document.getElementById('chkTrail').checked && stateData.trail && stateData.trail.length > 1) {
    ctx.beginPath();
    ctx.strokeStyle = 'rgba(249,115,22,0.75)';
    ctx.lineWidth = 2.1;
    stateData.trail.forEach(([tx, ty], i) => {
      const p = worldToCanvas(tx, ty, w, h);
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    });
    ctx.stroke();
  }

  if (stateData.active_path && stateData.active_path.length > 1) {
    ctx.save();
    ctx.beginPath();
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.3;
    stateData.active_path.forEach(([px, py], i) => {
      const p = worldToCanvas(px, py, w, h);
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    });
    ctx.stroke();
    ctx.restore();
  }

  if (document.getElementById('chkScan').checked && stateData.scan_pts) {
    ctx.fillStyle = 'rgba(74,222,128,0.82)';
    stateData.scan_pts.forEach(([sx, sy]) => {
      const p = worldToCanvas(sx, sy, w, h);
      ctx.fillRect(p.x - 1.5, p.y - 1.5, 3, 3);
    });
  }

  // Tüm aktif (kaldırılmamış) engelleri kimlik bazında haritada göster
  const drawnObs = [];
  (stateData.active_obstacles || []).forEach(ob => {
    if (!ob.active || ob.x === null || ob.y === null) return;
    drawnObs.push({ x: ob.x, y: ob.y, label: `ENGEL ${ob.id}` });
  });
  (stateData.obstacle_alerts || []).forEach(al => {
    if (al.cleared || al.active === false) return;
    if (drawnObs.some(o => Math.hypot(o.x - al.x, o.y - al.y) < 0.55)) return;
    drawnObs.push({ x: al.x, y: al.y, label: `ENGEL #${al.alert_id}` });
  });
  drawnObs.forEach(al => {
    const p = worldToCanvas(al.x, al.y, w, h);
    ctx.beginPath();
    ctx.arc(p.x, p.y, 7, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(239,68,68,0.88)';
    ctx.fill();
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.fillStyle = '#fecaca';
    ctx.font = 'bold 9.5px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(al.label, p.x, p.y + 17);
  });

  // Kalıcı RFID işaretçileri
  if (document.getElementById('chkRfid').checked && stateData.rfid_tags) {
    stateData.rfid_tags.forEach(tag => {
      const p = worldToCanvas(tag.map_x, tag.map_y, w, h);
      const col = tag.reader_source === 'istasyon_rfid' ? '#e879f9' : '#facc15';
      ctx.save();
      ctx.translate(p.x, p.y);
      ctx.rotate(Math.PI / 4);
      ctx.fillStyle = col;
      ctx.fillRect(-5.5, -5.5, 11, 11);
      ctx.strokeStyle = '#0d121a';
      ctx.lineWidth = 1.4;
      ctx.strokeRect(-5.5, -5.5, 11, 11);
      ctx.restore();

      const txt = tag.tag_id;
      ctx.font = 'bold 10px sans-serif';
      const tw = ctx.measureText(txt).width + 8;
      ctx.fillStyle = 'rgba(13,18,26,0.9)';
      ctx.fillRect(p.x - tw / 2, p.y - 24, tw, 15);
      ctx.strokeStyle = col;
      ctx.lineWidth = 1;
      ctx.strokeRect(p.x - tw / 2, p.y - 24, tw, 15);
      ctx.fillStyle = '#fff';
      ctx.textAlign = 'center';
      ctx.fillText(txt, p.x, p.y - 13);
    });
  }

  // Forklift
  const rp = worldToCanvas(stateData.pose.x, stateData.pose.y, w, h);
  ctx.save();
  ctx.translate(rp.x, rp.y);
  ctx.rotate(-stateData.pose.yaw);
  const len = 0.80 * scale, wid = 0.58 * scale, flen = 0.60 * scale;
  ctx.fillStyle = stateData.is_loaded ? '#60a5fa' : '#94a3b8';
  ctx.fillRect(-len / 2 - flen, -0.18 * scale, flen, 0.08 * scale);
  ctx.fillRect(-len / 2 - flen,  0.10 * scale, flen, 0.08 * scale);
  if (stateData.is_loaded) {
    ctx.fillStyle = 'rgba(59,130,246,0.68)';
    ctx.strokeStyle = '#93c5fd';
    ctx.lineWidth = 1.4;
    ctx.fillRect(-len / 2 - flen, -0.32 * scale, flen, 0.64 * scale);
    ctx.strokeRect(-len / 2 - flen, -0.32 * scale, flen, 0.64 * scale);
  }
  ctx.fillStyle = '#f97316';
  ctx.strokeStyle = '#fff7ed';
  ctx.lineWidth = 1.8;
  ctx.fillRect(-len / 2, -wid / 2, len, wid);
  ctx.strokeRect(-len / 2, -wid / 2, len, wid);
  ctx.beginPath();
  ctx.moveTo(len / 2 + 6, 0);
  ctx.lineTo(len / 2 - 4, -5);
  ctx.lineTo(len / 2 - 4, 5);
  ctx.closePath();
  ctx.fillStyle = '#fff';
  ctx.fill();
  ctx.restore();
}

function updateUI(d) {
  stateData = d;
  document.getElementById('bConn').textContent = 'ROS 2: Canlı';
  document.getElementById('bConn').className = 'badge ok';

  const doorOpen = (d.door_pos || 0) > 0.5;
  document.getElementById('bDoor').textContent = doorOpen ? 'Kapı: Açık' : 'Kapı: Kapalı';
  document.getElementById('bDoor').className = 'badge ' + (doorOpen ? 'ok' : 'warn');

  document.getElementById('bObs').textContent = d.obstacle_detected ? `Engel: Dur (${d.min_obstacle_distance.toFixed(2)}m)` : 'Engel: Yok';
  document.getElementById('bObs').className = 'badge ' + (d.obstacle_detected ? 'err' : 'ok');

  document.getElementById('bEstop').textContent = d.emergency_stop_active ? 'Acil Durdurma: Aktif' : 'Acil Durdurma: Normal';
  document.getElementById('bEstop').className = 'badge ' + (d.emergency_stop_active ? 'err' : 'ok');

  const pen = d.penalties || { total_penalty_points: 0, counts: {}, events: [] };
  document.getElementById('bPen').textContent = `Ceza: ${pen.total_penalty_points} Puan`;
  document.getElementById('bPen').className = 'badge ' + (pen.total_penalty_points > 0 ? 'err' : 'ok');

  const elec = d.electrical || { voltage_v: 52.0, current_a: 2.4, power_w: 125.0, battery_pct: d.battery_percentage };
  const battBadge = document.getElementById('bBatt');
  if (elec.charging) {
    battBadge.textContent = `⚡ Şarj oluyor: %${elec.battery_pct.toFixed(1)}`;
    battBadge.className = 'badge ok';
  } else if (elec.charge_completed) {
    battBadge.textContent = `✓ Şarj tamamlandı (%${elec.battery_pct.toFixed(0)})`;
    battBadge.className = 'badge ok';
  } else if (elec.going_to_charger) {
    battBadge.textContent = `Şarja gidiliyor: %${elec.battery_pct.toFixed(1)}`;
    battBadge.className = 'badge warn';
  } else {
    battBadge.textContent = `Batarya: %${elec.battery_pct.toFixed(1)}`;
    battBadge.className = 'badge ' + (elec.battery_pct < 25 ? 'err' : (elec.battery_pct < 50 ? 'warn' : 'ok'));
  }

  // 15 sn engel uyarı bandı + sesli ikaz
  const ws = d.warning_sound || {};
  const wb = document.getElementById('warnBanner');
  if (ws.active) {
    wb.className = 'warn-banner show';
    document.getElementById('warnText').textContent =
      `ENGEL İKAZI (${ws.is_loaded ? 'Yüklü' : 'Boş'}): 15 sn kuralı bekleniyor — sesli uyarı aktif`;
    document.getElementById('warnCountdown').textContent =
      `${(ws.elapsed_sec || 0).toFixed(1)} / ${(ws.wait_limit_sec || 15).toFixed(0)} sn`;
    const stamp = `${ws.timestamp}-${ws.elapsed_sec}`;
    if (stamp !== lastBeepStamp) {
      lastBeepStamp = stamp;
      playWarningBeep();
    }
  } else {
    wb.className = 'warn-banner';
  }

  document.getElementById('poseText').textContent =
    `X:${d.pose.x.toFixed(2)} m  Y:${d.pose.y.toFixed(2)} m  Yön:${d.pose.yaw_deg.toFixed(1)}°`;
  document.getElementById('vLin').textContent = d.linear_speed.toFixed(2);
  document.getElementById('vAng').textContent = d.angular_speed.toFixed(2);
  document.getElementById('tActive').textContent = fmtTime(d.active_mission_sec);
  document.getElementById('tTotal').textContent = fmtTime(d.total_session_sec);

  document.getElementById('eSoc').textContent = `%${elec.battery_pct.toFixed(1)}`;
  const eSocSub = document.getElementById('eSocSub');
  if (elec.charging) {
    eSocSub.textContent = '⚡ Şarj oluyor';
    eSocSub.style.color = '#4ade80';
  } else if (elec.charge_completed) {
    eSocSub.textContent = '✓ Şarj tamamlandı';
    eSocSub.style.color = '#38bdf8';
  } else if (elec.idle_to_charger_remaining_sec > 0) {
    eSocSub.textContent = `Şarja ${elec.idle_to_charger_remaining_sec.toFixed(1)}s`;
    eSocSub.style.color = '#fcd34d';
  } else {
    eSocSub.textContent = 'LiFePO4';
    eSocSub.style.color = '';
  }
  document.getElementById('eVolt').textContent = elec.voltage_v.toFixed(1);
  document.getElementById('eCurr').textContent = elec.current_a.toFixed(1);
  document.getElementById('ePow').textContent = Math.round(elec.power_w);
  const trStance = (m) => ({
    'NORMAL': 'Normal',
    'FLEX_OFFSET': 'Esnek Hiza',
    'SAFE_ANGLED_HOLD': 'Güvenli Açılı Duruş',
    'LINE_OBSTACLE_BREAKOUT': 'Şerit Engel Çıkışı'
  }[m] || m || 'Normal');
  const trNode = (n) => {
    const s = String(n || '-');
    if (s === 'START') return 'BAŞLANGIÇ';
    if (s === 'CHARGER') return 'ŞARJ';
    if (s === 'PLAN_RF') return 'RF-PLANLAMA';
    if (s === 'ALL-6') return 'TÜMÜ (6/6)';
    if (s.startsWith('SCAN_')) return 'TARAMA-' + s.slice(5);
    return s;
  };
  const trRole = (r) => ({
    'pickup': 'Yük Alım',
    'dropoff': 'Yük Teslim',
    'dispatch': 'Yönlendirme'
  }[r] || r || '-');
  const stMode = trStance((d.stance_state && d.stance_state.stance_mode) ? d.stance_state.stance_mode : 'NORMAL');
  document.getElementById('kvForkTop').textContent =
    `Çatal: ${(d.fork_pos_m * 100).toFixed(1)} cm | ${d.is_loaded ? 'Yüklü (75 kg)' : 'Yüksüz'} | Duruş: ${stMode}`;

  const stateEl = document.getElementById('stateBanner');
  stateEl.textContent = (d.state_name || 'Bekleniyor').replace(' (idle)', '');
  if (elec.charging) {
    stateEl.style.borderLeftColor = '#22c55e';
    stateEl.style.background = 'rgba(34,197,94,0.18)';
  } else if (elec.charge_completed) {
    stateEl.style.borderLeftColor = '#38bdf8';
    stateEl.style.background = 'rgba(56,189,248,0.16)';
  } else {
    stateEl.style.borderLeftColor = '';
    stateEl.style.background = '';
  }
  const pTgt = trNode(d.pickup_target || '?');
  const dTgt = trNode(d.dropoff_target || '?');
  document.getElementById('taskBadge').textContent = `Görev: ${pTgt} → ${dTgt}`;
  document.getElementById('kvNode').textContent = `${trNode(d.current_node)} / ${d.last_qr_id}`;
  document.getElementById('kvObsDist').textContent = `${d.min_obstacle_distance.toFixed(2)} m`;
  document.getElementById('kvCte').textContent = `${(d.cross_track_error_m * 100).toFixed(2)} cm`;
  document.getElementById('kvGoal').textContent =
    `${(d.goal_position_error_m * 100).toFixed(1)} cm / ${d.goal_heading_error_deg.toFixed(1)}°`;
  document.getElementById('kvWheels').textContent =
    `${d.left_wheel_vel.toFixed(1)} / ${d.right_wheel_vel.toFixed(1)} rad/s`;

  const kvPen = document.getElementById('kvPenalty');
  kvPen.textContent = pen.total_penalty_points === 0
    ? '0 puan (İhlal yok)'
    : `${pen.total_penalty_points} puan (${(pen.events || []).length} olay)`;
  kvPen.style.color = pen.total_penalty_points === 0 ? '#4ade80' : '#f87171';
  document.getElementById('plcLast').textContent = `${String(d.last_plc_rx || '').replace(' (DOOR_OPEN_PROCEED)', '')}`;

  const lay = d.station_layout || {};
  const rfdObj = d.rf_decision || {};
  const mp = rfdObj.matched_pairs || {};
  const matchedSummary = Object.keys(mp).sort().map(k => {
    const m = mp[k];
    return `${k}[${m.match_code || '-'}]→${m.target}(${m.status || 'Eşleşti'})`;
  }).join(' | ');
  if (lay.slots) {
    const discCnt = Number(lay.discovered_count || 0);
    const totCnt = Number(lay.total_slots || 6);
    const sumTxt = lay.summary || `Keşif (${discCnt}/${totCnt}): L1=? L2=? L3=? R1=? R2=? R3=?`;
    document.getElementById('rfLayoutBox').textContent =
      `Düzen #${lay.seed || '-'} | ${sumTxt} | Dinamik RF Eşleşme: ${matchedSummary || (discCnt < totCnt ? 'Boş keşif sürüyor (gizli A-F okunuyor)...' : 'Eşleşme hesaplanıyor...')}`;
  } else {
    document.getElementById('rfLayoutBox').textContent =
      'Gizli A-F Keşif (0/6): L1=? L2=? L3=? R1=? R2=? R3=? — RF taraması bekleniyor...';
  }
  const rfd = rfdObj.latest ? rfdObj.latest : null;
  if (rfd) {
    document.getElementById('rfDecisionBox').textContent =
      `Dinamik RF Kararı (${rfd.timestamp || '-'}): ${rfd.tag_id} | ${trNode(rfd.source_station)} → ${trNode(rfd.resolved_target)} — ${rfd.reason || ''}`;
  }

  manualActive = !!d.manual_switch_active;
  document.getElementById('modeLbl').textContent = manualActive ? 'Mod: Manuel' : 'Mod: Otomatik';
  document.getElementById('btnMode').textContent = manualActive ? 'Otomatik Mod' : 'Manuel Mod';
  document.querySelectorAll('.mbtn').forEach(b => b.disabled = !manualActive);

  // Engel bildirimleri (geçmiş korunur, kaldırılanlar etiketlenir)
  const alerts = d.obstacle_alerts || [];
  document.getElementById('alertCount').textContent = `${alerts.length} bildirim`;
  const alertSig = alerts.map(a => `${a.alert_id}:${a.cleared ? 1 : 0}`).join(',');
  if (alertSig !== lastAlertCount) {
    lastAlertCount = alertSig;
    const alEl = document.getElementById('alertList');
    if (alerts.length === 0) {
      alEl.innerHTML = '<div style="color:#64748b;font-size:11.5px">Henüz engel bildirimi oluşmadı.</div>';
    } else {
      alEl.innerHTML = alerts.slice().reverse().map(a => `
        <div class="alert-item" style="${a.cleared ? 'border-color:rgba(34,197,94,0.35);opacity:0.86' : ''}">
          <img src="data:image/jpeg;base64,${a.image_b64 || ''}" alt="Engel fotoğrafı">
          <div class="alert-meta">
            <strong style="color:${a.cleared ? '#4ade80' : '#fbbf24'}">${a.title} #${a.alert_id} (${a.timestamp}) ${a.cleared ? '[Kaldırıldı]' : '[Aktif]'}</strong>
            <span>Konum: <b>(${a.x.toFixed(2)}, ${a.y.toFixed(2)}) m</b></span>
            <span>Mesafe: ${a.distance_m.toFixed(2)} m | Durum: ${a.is_loaded ? 'Yüklü' : 'Boş'}</span>
          </div>
        </div>
      `).join('');
    }
  }

  // Aktif çoklu engel listesi (her biri tekil olarak kaldırılabilir)
  const actObs = (d.active_obstacles || []).filter(o => o.active);
  const actObsEl = document.getElementById('activeObsList');
  if (actObs.length === 0) {
    actObsEl.innerHTML = '<span style="color:#64748b">Aktif test engeli yok.</span>';
  } else {
    actObsEl.innerHTML = actObs.map(o =>
      `<button class="warn" style="padding:3px 7px;font-size:10.5px" onclick="sendObsTest('remove','${o.id}')">${o.id} (${o.x.toFixed(2)}, ${o.y.toFixed(2)}) ×</button>`
    ).join('');
  }

  // RFID tablosu
  const tags = d.rfid_tags || [];
  document.getElementById('rfidCount').textContent = `${tags.length} etiket`;
  const tbody = document.getElementById('rfidTbody');
  if (tags.length === 0) {
    tbody.innerHTML = '<tr><td colspan="5" style="color:#64748b">Henüz RFID okunmadı.</td></tr>';
  } else {
    tbody.innerHTML = tags.slice().reverse().map(t => `
      <tr>
        <td style="color:${t.reader_source === 'istasyon_rfid' ? '#e879f9' : '#facc15'};font-weight:700">${t.tag_id}</td>
        <td>${t.station || t.active_node}</td>
        <td>(${t.map_x.toFixed(2)}, ${t.map_y.toFixed(2)})</td>
        <td>${t.cargo_desc || trRole(t.role)}</td>
        <td>${t.read_time_str}</td>
      </tr>
    `).join('');
  }

  renderCanvas();
}

async function pollState() {
  try {
    const r = await fetch('/api/state', { cache: 'no-store' });
    if (r.ok) updateUI(await r.json());
  } catch (e) {
    document.getElementById('bConn').textContent = 'Bağlantı Yok';
    document.getElementById('bConn').className = 'badge err';
  }
}

async function pollMap() {
  try {
    const r = await fetch('/api/map', { cache: 'no-store' });
    if (r.ok) {
      const m = await r.json();
      if (m.width > 0) { mapData = m; buildMapImage(m); renderCanvas(); }
    }
  } catch (e) {}
}

async function sendRfidTest(forcedId) {
  const tagId = forcedId || document.getElementById('rfidInput').value.trim() || 'RFID-TEST-01';
  await fetch('/api/rfid_test', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ tag_id: tagId, source: 'panel_test' })
  });
  pollState();
}

async function sendObsTest(action, obstacleId) {
  const payload = { action };
  if (obstacleId) payload.obstacle_id = obstacleId;
  await fetch('/api/obstacle_test', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload)
  });
  await pollState();
  await pollMap();
  setTimeout(() => { pollState(); pollMap(); }, 350);
}

async function sendCtrl(action) {
  await fetch('/api/control', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action })
  });
  pollState();
}

function toggleMode() { sendCtrl(manualActive ? 'mode_auto' : 'mode_manual'); }
async function sendManual(vx, wz) {
  await fetch('/api/control', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action: 'manual_vel', vx, wz })
  });
}
async function sendFork(height) {
  await fetch('/api/control', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action: 'fork_height', height })
  });
}

let lastVideoSig = '';
let cachedVideos = [];
let activeVideoName = '';

function trVideoStage(st) {
  return ({
    'YANASMA_ALMA': 'Alım Yanaşma',
    'YANASMA_BIRAKMA': 'Bırakma Yanaşma',
    'YUK_ALMA': 'Yük Alma',
    'YUK_BIRAKMA': 'Yük Bırakma'
  }[st] || st || 'Görev');
}

function openRecPlayer(idx) {
  const v = cachedVideos[idx];
  if (!v) return;
  activeVideoName = v.filename;
  const modal = document.getElementById('recModal');
  const vid = document.getElementById('recVideoEl');
  const layoutTag = v.camera_layout === 'split_front_rear' ? ' [SOL: ÖN | SAĞ: ARKA]' : '';
  document.getElementById('recModalTitle').textContent =
    `${v.station || '-'} — ${trVideoStage(v.stage)}${layoutTag} (${v.timestamp || '-'})`;
  document.getElementById('recModalMeta').textContent =
    `Saat: ${v.timestamp || '-'} | Konum: (${Number(v.x || 0).toFixed(2)}, ${Number(v.y || 0).toFixed(2)}) m | ` +
    `Kare: ${v.frames || '-'} | Süre: ${Number(v.duration_sec || 0).toFixed(1)} sn | Dosya: ${v.filename}`;
  document.querySelectorAll('.rec-chip').forEach((el, i) => {
    el.classList.toggle('active', i === idx);
  });
  vid.onerror = () => {
    document.getElementById('recModalMeta').textContent =
      `Kayıt oynatılmaya hazırlanıyor (${v.filename}) — Saat: ${v.timestamp || '-'} | Konum: (${Number(v.x || 0).toFixed(2)}, ${Number(v.y || 0).toFixed(2)}) m`;
  };
  vid.src = v.url;
  vid.load();
  modal.className = 'rec-modal show';
  vid.play().catch(() => {});
}

function closeRecPlayer() {
  activeVideoName = '';
  const modal = document.getElementById('recModal');
  const vid = document.getElementById('recVideoEl');
  vid.onerror = null;
  vid.pause();
  vid.removeAttribute('src');
  vid.load();
  modal.className = 'rec-modal';
  document.querySelectorAll('.rec-chip.active').forEach(el => el.classList.remove('active'));
}

window.addEventListener('keydown', (ev) => {
  if (ev.key === 'Escape' && document.getElementById('recModal').classList.contains('show')) {
    closeRecPlayer();
  }
});

async function pollVideos() {
  try {
    const r = await fetch('/api/videos', { cache: 'no-store' });
    if (!r.ok) return;
    const data = await r.json();
    const list = data.videos || [];
    const sig = list.map(v => `${v.filename}:${v.size_kb}:${v.frames}`).join('|');
    if (sig === lastVideoSig) return;
    lastVideoSig = sig;
    cachedVideos = list;
    document.getElementById('recCount').textContent = `${list.length} kayıt`;
    const box = document.getElementById('recChips');
    if (list.length === 0) {
      box.innerHTML = '<span style="font-size:11px;color:#64748b">Henüz görev kaydı bulunmuyor.</span>';
    } else {
      box.innerHTML = list.slice(0, 30).map((v, i) => `
        <button class="rec-chip${v.filename === activeVideoName ? ' active' : ''}" onclick="openRecPlayer(${i})" title="${v.filename}">
          ▶ ${v.time_short || v.timestamp} | ${v.station} (${trVideoStage(v.stage)})${v.camera_layout === 'split_front_rear' ? ' [ÖN+ARKA]' : ''} | (${Number(v.x || 0).toFixed(2)}, ${Number(v.y || 0).toFixed(2)}) m
        </button>
      `).join('');
    }
  } catch (e) {}
}

window.addEventListener('resize', renderCanvas);
setInterval(pollState, 80);
setInterval(pollMap, 280);
setInterval(pollVideos, 1000);
pollMap();
pollState();
pollVideos();
</script>
</body>
</html>
"""


class DashboardWebNode(Node):
    def __init__(self):
        super().__init__('dashboard_web_node')

        self.declare_parameter('web_host', '0.0.0.0')
        self.declare_parameter('web_port', 8085)
        self.declare_parameter('spawn_x', -5.2)
        self.declare_parameter('spawn_y', -2.15)
        self.declare_parameter('spawn_yaw', 1.57079632679)
        self.declare_parameter('video_record_dir', '')

        self.web_host = str(self.get_parameter('web_host').value)
        self.web_port = int(self.get_parameter('web_port').value)
        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        vdir = str(self.get_parameter('video_record_dir').value).strip()
        self.video_record_dir = vdir if vdir else os.path.expanduser('~/forklift_kayitlar')
        self.transcode_lock = threading.Lock()

        self.lock = threading.Lock()
        self.status = RobotStatus()
        self.pose_x = self.spawn_x
        self.pose_y = self.spawn_y
        self.pose_yaw = self.spawn_yaw
        self.loc_odom_received = False

        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.left_wheel_vel = 0.0
        self.right_wheel_vel = 0.0
        self.fork_pos_m = 0.0
        self.door_pos = 0.0
        self.min_obs_dist = 15.0

        self.session_start_mono = None
        self.total_session_sec = 0.0
        self.active_mission_sec = 0.0

        self.trail_pts = []
        self.active_path_pts = []
        self.scan_pts = []
        self.rfid_tags = []
        self.obstacle_alerts = []
        self.obstacle_seq = 0
        self.active_obstacles = []  # [{'id', 'model_name', 'x', 'y', 'active', 'created_at'}, ...]
        self.warning_sound = {'active': False}
        self.penalties = {'total_penalty_points': 0, 'counts': {}, 'events': []}
        self.electrical = {'voltage_v': 52.0, 'current_a': 2.4, 'power_w': 125.0, 'battery_pct': 100.0}
        self.stance_state = {'stance_mode': 'NORMAL', 'line_breakout': False, 'loop_recovery_count': 0}
        self.station_layout = {}
        self.rf_decision = {}
        self.map_payload = {'width': 0, 'height': 0, 'resolution': 0.05, 'origin_x': -8.0, 'origin_y': -5.5, 'data_b64': ''}

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(RobotStatus, '/robot/status', self.status_cb, 10)
        self.create_subscription(Odometry, '/localization/odom', self.loc_odom_cb, 20)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.wheel_odom_cb, 20)
        self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 20)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, latched_qos)
        self.create_subscription(Path, '/mission/robot_trail', self.trail_cb, 5)
        self.create_subscription(Path, '/mission/active_path', self.active_path_cb, 5)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Float32, '/safety/min_obstacle_distance', self.obs_dist_cb, 10)
        self.create_subscription(Float64, '/plc_door/cmd_pos', self.door_cb, 10)
        self.create_subscription(String, '/rfid/history_json', self.rfid_cb, latched_qos)
        self.create_subscription(String, '/safety/obstacle_alert', self.obs_alert_cb, 10)
        self.create_subscription(String, '/safety/warning_sound', self.warning_cb, 10)
        self.create_subscription(String, '/safety/penalties', self.penalties_cb, latched_qos)
        self.create_subscription(String, '/safety/stance_state', self.stance_cb, latched_qos)
        self.create_subscription(String, '/mission/station_layout', self.station_layout_cb, latched_qos)
        self.create_subscription(String, '/mission/rf_decision', self.rf_decision_cb, latched_qos)
        self.create_subscription(String, '/robot/electrical', self.electrical_cb, 10)

        self.pub_rfid_raw = self.create_publisher(String, '/rfid/raw_read', 10)
        self.pub_start = self.create_publisher(Bool, '/gui/start_mission', 10)
        self.pub_estop = self.create_publisher(Bool, '/hardware/emergency_stop', 10)
        self.pub_mode = self.create_publisher(Bool, '/hardware/mode_switch', 10)
        self.pub_battery = self.create_publisher(Float32, '/gui/set_battery', 10)
        self.pub_manual_vel = self.create_publisher(Twist, '/gui/manual_cmd_vel', 10)
        self.pub_fork_target = self.create_publisher(Float32, '/gui/fork_target_height', 10)
        self.pub_obs_cleared = self.create_publisher(String, '/safety/obstacle_cleared', 10)
        self.pub_active_obstacles = self.create_publisher(String, '/safety/active_obstacles', latched_qos)
        self._publish_active_obstacles()

        self.httpd = None
        self.http_thread = threading.Thread(target=self._run_http_server, daemon=True)
        self.http_thread.start()

        lan_ip = get_lan_ip()
        self.get_logger().info(
            f'Web kontrol paneli açık -> Yerel: http://localhost:{self.web_port} | '
            f'Ağ: http://{lan_ip}:{self.web_port}'
        )

    def status_cb(self, msg: RobotStatus):
        now = time.monotonic()
        with self.lock:
            self.status = msg
            self.active_mission_sec = float(msg.elapsed_time_sec)
            finished = 'tamamlandı' in (msg.last_plc_rx or '') and msg.state_id == RobotStatus.STATE_IDLE
            if msg.state_id != RobotStatus.STATE_IDLE:
                if self.session_start_mono is None:
                    self.session_start_mono = now
                self.total_session_sec = now - self.session_start_mono
            elif self.session_start_mono is not None and not finished:
                self.total_session_sec = now - self.session_start_mono

    def loc_odom_cb(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        with self.lock:
            self.loc_odom_received = True
            self.pose_x = float(msg.pose.pose.position.x)
            self.pose_y = float(msg.pose.pose.position.y)
            self.pose_yaw = yaw

    def wheel_odom_cb(self, msg: Odometry):
        with self.lock:
            self.linear_speed = float(msg.twist.twist.linear.x)
            self.angular_speed = float(msg.twist.twist.angular.z)
            if not self.loc_odom_received:
                ox = float(msg.pose.pose.position.x)
                oy = float(msg.pose.pose.position.y)
                q = msg.pose.pose.orientation
                oyaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
                c = math.cos(self.spawn_yaw)
                s = math.sin(self.spawn_yaw)
                self.pose_x = self.spawn_x + ox * c - oy * s
                self.pose_y = self.spawn_y + ox * s + oy * c
                self.pose_yaw = math.atan2(math.sin(self.spawn_yaw + oyaw), math.cos(self.spawn_yaw + oyaw))

    def joint_state_cb(self, msg: JointState):
        with self.lock:
            for i, name in enumerate(msg.name):
                if name == 'fork_lift_joint' and i < len(msg.position):
                    self.fork_pos_m = float(msg.position[i])
                elif name == 'left_wheel_joint' and i < len(msg.velocity):
                    self.left_wheel_vel = float(msg.velocity[i])
                elif name == 'right_wheel_joint' and i < len(msg.velocity):
                    self.right_wheel_vel = float(msg.velocity[i])

    def map_cb(self, msg: OccupancyGrid):
        raw_bytes = bytes((v & 0xFF) for v in msg.data)
        b64 = base64.b64encode(raw_bytes).decode('ascii')
        with self.lock:
            self.map_payload = {
                'width': int(msg.info.width),
                'height': int(msg.info.height),
                'resolution': float(msg.info.resolution),
                'origin_x': float(msg.info.origin.position.x),
                'origin_y': float(msg.info.origin.position.y),
                'data_b64': b64,
            }

    def trail_cb(self, msg: Path):
        step = max(1, len(msg.poses) // 600)
        pts = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in msg.poses[::step]]
        with self.lock:
            self.trail_pts = pts

    def active_path_cb(self, msg: Path):
        pts = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in msg.poses]
        with self.lock:
            self.active_path_pts = pts

    def scan_cb(self, msg: LaserScan):
        with self.lock:
            rx, ry, ryaw = self.pose_x, self.pose_y, self.pose_yaw
        lx = rx + 0.20 * math.cos(ryaw)
        ly = ry + 0.20 * math.sin(ryaw)
        pts = []
        step = max(1, len(msg.ranges) // 180)
        for i in range(0, len(msg.ranges), step):
            r = msg.ranges[i]
            if not math.isfinite(r) or r < 0.18 or r > msg.range_max:
                continue
            a = msg.angle_min + i * msg.angle_increment + ryaw
            pts.append([round(lx + r * math.cos(a), 2), round(ly + r * math.sin(a), 2)])
        with self.lock:
            self.scan_pts = pts

    def obs_dist_cb(self, msg: Float32):
        with self.lock:
            self.min_obs_dist = float(msg.data)

    def door_cb(self, msg: Float64):
        with self.lock:
            self.door_pos = float(msg.data)

    def rfid_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.rfid_tags = data.get('tags', [])
        except Exception:
            pass

    def _publish_active_obstacles(self):
        with self.lock:
            payload = {'obstacles': [dict(o) for o in self.active_obstacles if o.get('active', True)]}
        self.pub_active_obstacles.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def obs_alert_cb(self, msg: String):
        try:
            al = json.loads(msg.data)
            al['active'] = True
            al['cleared'] = False
            with self.lock:
                # Eşleşen aktif engel kimliği varsa ilişkilendir
                ax = al.get('x')
                ay = al.get('y')
                if ax is not None and ay is not None:
                    for ob in self.active_obstacles:
                        if ob.get('active') and math.hypot(ob['x'] - float(ax), ob['y'] - float(ay)) < 0.75:
                            al['obstacle_id'] = ob['id']
                            break
                self.obstacle_alerts.append(al)
                if len(self.obstacle_alerts) > 15:
                    self.obstacle_alerts = self.obstacle_alerts[-15:]
        except Exception:
            pass

    def warning_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.warning_sound = data
        except Exception:
            pass

    def penalties_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.penalties = data
        except Exception:
            pass

    def electrical_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.electrical = data
        except Exception:
            pass

    def stance_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.stance_state = data
        except Exception:
            pass

    def station_layout_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.station_layout = data
        except Exception:
            pass

    def rf_decision_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.rf_decision = data
        except Exception:
            pass

    def list_recorded_videos(self) -> dict:
        """~/forklift_kayitlar altındaki görev kayıtlarını saat + (x, y) loglarıyla eşleştirip listeler."""
        vdir = self.video_record_dir
        if not os.path.isdir(vdir):
            return {'videos': []}

        meta_by_file = {}
        log_path = os.path.join(vdir, 'task_video_log.jsonl')
        if os.path.isfile(log_path):
            try:
                with open(log_path, 'r', encoding='utf-8') as f:
                    for ln in f:
                        ln = ln.strip()
                        if not ln:
                            continue
                        try:
                            rec = json.loads(ln)
                        except Exception:
                            continue
                        fname = os.path.basename(str(rec.get('video_file', '')))
                        if not fname:
                            continue
                        info = meta_by_file.setdefault(fname, {
                            'timestamp': '',
                            'station': '',
                            'stage': '',
                            'camera_layout': '',
                            'x': 0.0,
                            'y': 0.0,
                            'frames': 0,
                            'duration_sec': 0.0,
                        })
                        if rec.get('camera_layout'):
                            info['camera_layout'] = str(rec.get('camera_layout'))
                        ev = rec.get('event', '')
                        if ev == 'START' and not info['timestamp']:
                            info['timestamp'] = str(rec.get('timestamp', ''))
                            info['station'] = str(rec.get('station', ''))
                            info['stage'] = str(rec.get('stage', ''))
                            info['x'] = float(rec.get('x', 0.0))
                            info['y'] = float(rec.get('y', 0.0))
                        elif ev in ('STAGE_CHANGE', 'STOP', 'FRAME_TICK'):
                            if rec.get('stage'):
                                info['stage'] = str(rec.get('stage'))
                            if rec.get('station'):
                                info['station'] = str(rec.get('station'))
                            if 'x' in rec:
                                info['x'] = float(rec.get('x', info['x']))
                            if 'y' in rec:
                                info['y'] = float(rec.get('y', info['y']))
                            if 'frames' in rec:
                                info['frames'] = int(rec.get('frames', info['frames']))
                            if 'duration_sec' in rec:
                                info['duration_sec'] = float(rec.get('duration_sec', info['duration_sec']))
                            if ev == 'STOP' and rec.get('timestamp'):
                                info['timestamp'] = str(rec.get('timestamp'))
            except Exception:
                pass

        videos = []
        try:
            entries = sorted(
                (
                    f for f in os.listdir(vdir)
                    if os.path.isfile(os.path.join(vdir, f))
                    and f.lower().endswith(('.mp4', '.webm', '.avi'))
                ),
                key=lambda fn: os.path.getmtime(os.path.join(vdir, fn)),
                reverse=True,
            )
        except Exception:
            entries = []

        for fn in entries:
            full = os.path.join(vdir, fn)
            try:
                sz_kb = round(os.path.getsize(full) / 1024.0, 1)
                if sz_kb < 1.0:
                    continue
                mtime_str = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(os.path.getmtime(full)))
            except Exception:
                continue
            meta = meta_by_file.get(fn, {})
            ts = meta.get('timestamp') or mtime_str
            time_short = ts.split(' ')[-1] if ' ' in ts else ts
            # Dosya adından yedek istasyon/aşama çıkarımı
            station = meta.get('station', '')
            stage = meta.get('stage', '')
            if not station:
                parts = os.path.splitext(fn)[0].split('_')
                if len(parts) >= 4:
                    station = parts[3]
                    stage = '_'.join(parts[4:]) if len(parts) > 4 else 'KAYIT'
            videos.append({
                'filename': fn,
                'url': '/api/video/' + urllib.parse.quote(fn),
                'timestamp': ts,
                'time_short': time_short,
                'station': station or '-',
                'stage': stage or 'GÖREV',
                'camera_layout': meta.get('camera_layout', ''),
                'x': round(float(meta.get('x', 0.0)), 2),
                'y': round(float(meta.get('y', 0.0)), 2),
                'frames': int(meta.get('frames', 0)),
                'duration_sec': round(float(meta.get('duration_sec', 0.0)), 1),
                'size_kb': sz_kb,
            })
        return {'videos': videos}

    def resolve_playable_video_path(self, raw_name: str):
        """Güvenli dosya doğrulaması yapar; eski mp4v kayıtları tarayıcı için tek seferlik H.264 (avc1) önbelleğe çevirir."""
        fn = os.path.basename(urllib.parse.unquote(raw_name.split('?', 1)[0]))
        if not fn or fn in ('.', '..') or not fn.lower().endswith(('.mp4', '.webm', '.avi')):
            return None, ''
        src_path = os.path.join(self.video_record_dir, fn)
        if not os.path.isfile(src_path):
            return None, ''

        if fn.lower().endswith('.webm'):
            return src_path, 'video/webm'
        if fn.lower().endswith('.avi'):
            return src_path, 'video/x-msvideo'

        # MP4 zaten H.264 (avc1) ise doğrudan sun (moov atomu sonda olabileceğinden baş + son 64KB kontrol edilir)
        try:
            fsize = os.path.getsize(src_path)
            with open(src_path, 'rb') as f:
                head = f.read(65536)
                tail = b''
                if fsize > 65536:
                    f.seek(max(0, fsize - 65536))
                    tail = f.read(65536)
            if b'avc1' in head or b'avc1' in tail:
                return src_path, 'video/mp4'
        except Exception:
            return src_path, 'video/mp4'

        # Eski mp4v kaydıysa HTML5 <video> uyumu için tek seferlik avc1 önbellek oluştur
        cache_dir = os.path.join(self.video_record_dir, '.web_cache')
        cache_path = os.path.join(cache_dir, fn)
        with self.transcode_lock:
            if (
                os.path.isfile(cache_path)
                and os.path.getsize(cache_path) > 1024
                and os.path.getmtime(cache_path) >= os.path.getmtime(src_path)
            ):
                return cache_path, 'video/mp4'
            tmp_path = cache_path + '.tmp.mp4'
            try:
                os.makedirs(cache_dir, exist_ok=True)
                cap = cv2.VideoCapture(src_path)
                if not cap.isOpened():
                    return src_path, 'video/mp4'
                fps = cap.get(cv2.CAP_PROP_FPS) or 15.0
                w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                out = cv2.VideoWriter(tmp_path, cv2.VideoWriter_fourcc(*'avc1'), fps, (w, h))
                if not out.isOpened():
                    cap.release()
                    out.release()
                    return src_path, 'video/mp4'
                while True:
                    ok, frame = cap.read()
                    if not ok:
                        break
                    out.write(frame)
                cap.release()
                out.release()
                if os.path.isfile(tmp_path) and os.path.getsize(tmp_path) > 1024:
                    os.replace(tmp_path, cache_path)
                    return cache_path, 'video/mp4'
            except Exception:
                pass
            finally:
                if os.path.isfile(tmp_path):
                    try:
                        os.remove(tmp_path)
                    except Exception:
                        pass
        return src_path, 'video/mp4'

    def get_state_dict(self) -> dict:
        with self.lock:
            st = self.status
            return {
                'pose': {
                    'x': round(self.pose_x, 3),
                    'y': round(self.pose_y, 3),
                    'yaw': round(self.pose_yaw, 4),
                    'yaw_deg': round(math.degrees(self.pose_yaw), 1),
                },
                'linear_speed': round(self.linear_speed, 3),
                'angular_speed': round(self.angular_speed, 3),
                'left_wheel_vel': round(self.left_wheel_vel, 2),
                'right_wheel_vel': round(self.right_wheel_vel, 2),
                'fork_pos_m': round(self.fork_pos_m, 4),
                'door_pos': round(self.door_pos, 3),
                'min_obstacle_distance': round(self.min_obs_dist, 3),
                'active_mission_sec': round(self.active_mission_sec, 1),
                'total_session_sec': round(self.total_session_sec, 1),
                'state_id': int(st.state_id),
                'state_name': st.state_name or 'Göreve hazır bekleme (idle)',
                'manual_switch_active': bool(st.manual_switch_active),
                'emergency_stop_active': bool(st.emergency_stop_active),
                'obstacle_detected': bool(st.obstacle_detected),
                'is_loaded': bool(st.is_loaded),
                'battery_percentage': round(float(st.battery_percentage or 100.0), 1),
                'pickup_target': st.current_pickup_target or '-',
                'dropoff_target': st.current_dropoff_target or '-',
                'current_node': st.current_node or 'START',
                'last_qr_id': st.last_qr_id or 'YOK',
                'cross_track_error_m': float(st.cross_track_error_m),
                'goal_position_error_m': float(st.goal_position_error_m),
                'goal_heading_error_deg': float(st.goal_heading_error_deg),
                'last_plc_rx': st.last_plc_rx or '-',
                'trail': list(self.trail_pts),
                'active_path': list(self.active_path_pts),
                'scan_pts': list(self.scan_pts),
                'rfid_tags': list(self.rfid_tags),
                'obstacle_alerts': list(self.obstacle_alerts),
                'active_obstacles': [dict(o) for o in self.active_obstacles if o.get('active', True)],
                'active_obstacle': (
                    dict(self.active_obstacles[-1])
                    if self.active_obstacles
                    else {'active': False, 'x': None, 'y': None, 'id': '', 'model_name': ''}
                ),
                'warning_sound': dict(self.warning_sound),
                'penalties': dict(self.penalties),
                'electrical': dict(self.electrical),
                'stance_state': dict(self.stance_state),
                'station_layout': dict(self.station_layout),
                'rf_decision': dict(self.rf_decision),
            }

    def handle_control(self, data: dict):
        action = str(data.get('action', '')).strip()
        if action == 'start_mission':
            self.pub_start.publish(Bool(data=True))
        elif action == 'estop_on':
            self.pub_estop.publish(Bool(data=True))
        elif action == 'estop_off':
            self.pub_estop.publish(Bool(data=False))
        elif action == 'mode_manual':
            self.pub_mode.publish(Bool(data=True))
        elif action == 'mode_auto':
            self.pub_mode.publish(Bool(data=False))
        elif action == 'low_battery':
            self.pub_battery.publish(Float32(data=18.0))
        elif action == 'manual_vel':
            t = Twist()
            t.linear.x = float(data.get('vx', 0.0))
            t.angular.z = float(data.get('wz', 0.0))
            self.pub_manual_vel.publish(t)
        elif action == 'fork_height':
            self.pub_fork_target.publish(Float32(data=float(data.get('height', 0.0))))

    def handle_rfid_test(self, data: dict):
        tag_id = str(data.get('tag_id', 'RFID-TEST-01')).strip() or 'RFID-TEST-01'
        source = str(data.get('source', 'panel_test')).strip() or 'panel_test'
        self.pub_rfid_raw.publish(String(data=json.dumps({'tag_id': tag_id, 'source': source}, ensure_ascii=False)))

    def _run_ign_service(self, service: str, reqtype: str, req: str, timeout_s: float = 2.5) -> bool:
        try:
            res = subprocess.run(
                [
                    'ign', 'service', '-s', service,
                    '--reqtype', reqtype,
                    '--reptype', 'ignition.msgs.Boolean',
                    '--timeout', str(int(timeout_s * 1000)),
                    '--req', req,
                ],
                capture_output=True, text=True, timeout=timeout_s + 1.0
            )
            return res.returncode == 0 and ('data: true' in (res.stdout or '').lower())
        except Exception as exc:
            self.get_logger().warn(f'Gazebo servisi başarısız ({service}): {exc}')
            return False

    def _remove_gazebo_model(self, model_name: str) -> bool:
        removed = self._run_ign_service(
            '/world/teknofest_factory/remove',
            'ignition.msgs.Entity',
            f'name: "{model_name}", type: MODEL',
            timeout_s=2.5,
        )
        if not removed:
            # Model silinemediyse önce saha dışına taşı, ardından silmeyi bir kez daha dene
            self._run_ign_service(
                '/world/teknofest_factory/set_pose',
                'ignition.msgs.Pose',
                f'name: "{model_name}", position: {{x: 99.0, y: 99.0, z: -10.0}}',
                timeout_s=1.5,
            )
            removed = self._run_ign_service(
                '/world/teknofest_factory/remove',
                'ignition.msgs.Entity',
                f'name: "{model_name}", type: MODEL',
                timeout_s=2.0,
            )
        return removed

    def handle_obstacle_test(self, data: dict) -> dict:
        action = str(data.get('action', '')).strip()
        if action == 'spawn':
            # Mevcut aktif engeller ASLA silinmez/üzerine yazılmaz; her yeni engel benzersiz kimlikle eklenir
            with self.lock:
                rx, ry, ryaw = self.pose_x, self.pose_y, self.pose_yaw
                existing_pts = [(o['x'], o['y']) for o in self.active_obstacles if o.get('active', True)]

            if 'x' in data and 'y' in data:
                ox = max(-6.45, min(6.45, float(data['x'])))
                oy = max(-4.05, min(4.05, float(data['y'])))
            else:
                try:
                    dist = float(data.get('distance', 1.45))
                except Exception:
                    dist = 1.45
                dist = max(0.75, min(2.60, dist))
                ox = max(-6.45, min(6.45, rx + dist * math.cos(ryaw)))
                oy = max(-4.05, min(4.05, ry + dist * math.sin(ryaw)))
                # Aynı koordinatta çakışma olmaması için gerekirse küçük bir ofset uygula
                if any(math.hypot(ox - ex, oy - ey) < 0.45 for (ex, ey) in existing_pts):
                    ox = max(-6.45, min(6.45, rx + min(2.60, dist + 0.55) * math.cos(ryaw)))
                    oy = max(-4.05, min(4.05, ry + min(2.60, dist + 0.55) * math.sin(ryaw)))

            with self.lock:
                self.obstacle_seq += 1
                obs_id = f'obs_{self.obstacle_seq}'
                model_name = f'panel_obstacle_{self.obstacle_seq}'

            sdf = (
                f'<sdf version="1.8"><model name="{model_name}"><static>true</static>'
                f'<pose>{ox:.3f} {oy:.3f} 0.40 0 0 0</pose>'
                '<link name="link"><collision name="c"><geometry><box><size>0.28 0.45 0.80</size></box></geometry></collision>'
                '<visual name="v"><geometry><box><size>0.28 0.45 0.80</size></box></geometry>'
                '<material><ambient>0.95 0.78 0.05 1</ambient><diffuse>0.95 0.78 0.05 1</diffuse></material></visual>'
                '</link></model></sdf>'
            )
            ok = self._run_ign_service(
                '/world/teknofest_factory/create',
                'ignition.msgs.EntityFactory',
                f"sdf: '{sdf}'",
                timeout_s=3.0,
            )
            entry = {
                'id': obs_id,
                'model_name': model_name,
                'x': round(ox, 2),
                'y': round(oy, 2),
                'active': True,
                'created_at': time.strftime('%H:%M:%S'),
            }
            if ok:
                with self.lock:
                    self.active_obstacles.append(entry)
                    total_active = len(self.active_obstacles)
                self._publish_active_obstacles()
                self.get_logger().info(
                    f'Yeni engel eklendi ({obs_id} / {model_name}): ({ox:.2f}, {oy:.2f}) m '
                    f'[toplam aktif engel: {total_active}].'
                )
            return {
                'ok': ok,
                'action': 'spawn',
                'obstacle_id': obs_id,
                'model_name': model_name,
                'x': round(ox, 2),
                'y': round(oy, 2),
                'active_count': len(self.active_obstacles),
            }

        elif action == 'remove':
            req_id = str(data.get('obstacle_id') or data.get('id') or data.get('model_name') or '').strip()
            target = None
            with self.lock:
                if req_id:
                    for o in self.active_obstacles:
                        if o.get('id') == req_id or o.get('model_name') == req_id:
                            target = dict(o)
                            break
                elif self.active_obstacles:
                    # Kimlik verilmediyse yalnızca en son eklenen tekil engeli kaldır (diğerlerine dokunma)
                    target = dict(self.active_obstacles[-1])

            if target is None:
                return {'ok': False, 'action': 'remove', 'message': 'Kaldırılacak aktif engel bulunamadı.'}

            removed_main = self._remove_gazebo_model(target['model_name'])
            ox, oy = target['x'], target['y']
            now_str = time.strftime('%H:%M:%S')

            with self.lock:
                self.active_obstacles = [
                    o for o in self.active_obstacles if o.get('id') != target['id']
                ]
                remaining_obs = [dict(o) for o in self.active_obstacles if o.get('active', True)]
                # Yalnızca kaldırılan ilgili engele ait bildirimleri temizlendi olarak işaretle
                for al in self.obstacle_alerts:
                    same_id = (al.get('obstacle_id') == target['id'])
                    near_xy = (
                        al.get('x') is not None and al.get('y') is not None
                        and math.hypot(float(al['x']) - float(ox), float(al['y']) - float(oy)) <= 0.75
                    )
                    if same_id or near_xy:
                        al['active'] = False
                        al['cleared'] = True

                if len(remaining_obs) == 0:
                    self.warning_sound = {
                        'active': False,
                        'type': 'CLEAR',
                        'elapsed_sec': 0.0,
                        'wait_limit_sec': 15.0,
                        'remaining_sec': 15.0,
                        'is_loaded': bool(self.status.is_loaded),
                        'freq_hz': 880,
                        'timestamp': now_str,
                    }
                    self.status.obstacle_detected = False
                    if self.min_obs_dist < 1.5:
                        self.min_obs_dist = 3.0

            self._publish_active_obstacles()
            clear_payload = {
                'cleared': True,
                'obstacle_id': target['id'],
                'model_name': target['model_name'],
                'x': ox,
                'y': oy,
                'radius': 0.68,
                'remaining_active_count': len(remaining_obs),
                'remaining_obstacles': remaining_obs,
                'source': 'panel_remove',
                'timestamp': now_str,
            }
            self.pub_obs_cleared.publish(String(data=json.dumps(clear_payload, ensure_ascii=False)))
            self.get_logger().info(
                f'Yalnızca {target["id"]} ({target["model_name"]}) engeli kaldırıldı '
                f'(silindi={removed_main}, konum=({ox}, {oy}), kalan aktif engel={len(remaining_obs)}).'
            )
            return {
                'ok': True,
                'action': 'remove',
                'obstacle_id': target['id'],
                'removed': removed_main,
                'remaining_active_count': len(remaining_obs),
            }

        return {'ok': False, 'action': action}

    def _run_http_server(self):
        node_ref = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def _send_json(self, obj, code=200):
                body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Access-Control-Allow-Origin', '*')
                self.end_headers()
                self.wfile.write(body)

            def _serve_video(self, send_body: bool = True):
                raw_name = self.path[len('/api/video/'):]
                vpath, ctype = node_ref.resolve_playable_video_path(raw_name)
                if not vpath:
                    self.send_response(404)
                    self.end_headers()
                    return
                try:
                    fsize = os.path.getsize(vpath)
                    if fsize <= 0:
                        self.send_response(404)
                        self.end_headers()
                        return
                    range_hdr = self.headers.get('Range')
                    start = 0
                    end = fsize - 1
                    code = 200
                    if range_hdr and range_hdr.startswith('bytes='):
                        rng = range_hdr[6:].split(',')[0].strip()
                        if '-' in rng:
                            s_str, e_str = rng.split('-', 1)
                            if not s_str and e_str:
                                suffix = int(e_str)
                                if suffix <= 0:
                                    self.send_response(416)
                                    self.send_header('Content-Range', f'bytes */{fsize}')
                                    self.end_headers()
                                    return
                                start = max(0, fsize - suffix)
                                end = fsize - 1
                                code = 206
                            else:
                                start = int(s_str) if s_str else 0
                                end = min(fsize - 1, int(e_str)) if e_str else (fsize - 1)
                                if start < 0 or start >= fsize or start > end:
                                    self.send_response(416)
                                    self.send_header('Content-Range', f'bytes */{fsize}')
                                    self.end_headers()
                                    return
                                code = 206
                    length = (end - start) + 1
                    self.send_response(code)
                    self.send_header('Content-Type', ctype)
                    self.send_header('Accept-Ranges', 'bytes')
                    self.send_header('Content-Length', str(length))
                    if code == 206:
                        self.send_header('Content-Range', f'bytes {start}-{end}/{fsize}')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    if not send_body:
                        return
                    with open(vpath, 'rb') as vf:
                        vf.seek(start)
                        rem = length
                        while rem > 0:
                            chunk = vf.read(min(65536, rem))
                            if not chunk:
                                break
                            self.wfile.write(chunk)
                            rem -= len(chunk)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                except ValueError:
                    self.send_response(416)
                    self.end_headers()
                except Exception:
                    self.send_response(500)
                    self.end_headers()

            def do_HEAD(self):
                if self.path.startswith('/api/video/'):
                    self._serve_video(send_body=False)
                else:
                    self.send_response(200 if self.path in ('/', '/index.html', '/api/state', '/api/videos') else 404)
                    self.end_headers()

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    body = DASHBOARD_HTML.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path.startswith('/api/state'):
                    self._send_json(node_ref.get_state_dict())
                elif self.path.startswith('/api/map'):
                    with node_ref.lock:
                        mp = dict(node_ref.map_payload)
                    self._send_json(mp)
                elif self.path.startswith('/api/videos'):
                    self._send_json(node_ref.list_recorded_videos())
                elif self.path.startswith('/api/video/'):
                    self._serve_video(send_body=True)
                else:
                    self.send_response(404)
                    self.end_headers()

            def do_POST(self):
                length = int(self.headers.get('Content-Length', '0'))
                raw = self.rfile.read(length).decode('utf-8', errors='ignore') if length > 0 else '{}'
                try:
                    data = json.loads(raw)
                except Exception:
                    data = {}
                if self.path.startswith('/api/rfid_test'):
                    node_ref.handle_rfid_test(data)
                    self._send_json({'ok': True})
                elif self.path.startswith('/api/obstacle_test'):
                    res = node_ref.handle_obstacle_test(data)
                    self._send_json(res)
                elif self.path.startswith('/api/control'):
                    node_ref.handle_control(data)
                    self._send_json({'ok': True})
                else:
                    self.send_response(404)
                    self.end_headers()

        try:
            ThreadingHTTPServer.allow_reuse_address = True
            self.httpd = ThreadingHTTPServer((self.web_host, self.web_port), Handler)
            self.httpd.serve_forever()
        except Exception as exc:
            self.get_logger().error(f'Web panel sunucu hatası: {exc}')

    def shutdown_http(self):
        if self.httpd is not None:
            try:
                self.httpd.shutdown()
                self.httpd.server_close()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = DashboardWebNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown_http()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

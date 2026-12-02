#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
Ayrı Ekran / Tarayıcı Tabanlı Canlı Harita, RFID, Hız, Süre ve Kontrol Paneli Düğümü

Özellikler:
- Yerel HTTP sunucusu (varsayılan http://0.0.0.0:8085) üzerinden hem aynı bilgisayarda
  Gazebo Fortress'in yanında ayrı bir tarayıcı penceresinde, hem de aynı ağdaki
  laptop/tablet tarayıcılarında canlı izlenebilir.
- Canlı 2B LiDAR Haritası (/map), robot konumu/yönelimi, izlediği rota (/mission/robot_trail),
  aktif Dijkstra rotası (/mission/active_path), anlık LiDAR taraması (/scan) ve
  okundukça kalıcı beliren RFID etiketleri (/rfid/history_json).
- Anlık doğrusal hız (m/s), açısal hız (rad/s), sol/sağ tekerlek hızı (rad/s) ve çatal yüksekliği (cm).
- Aktif görev süresi ve toplam oturum/çoklu görev süresi.
- Görev durumu, PLC kapısı, engel/E-Stop/batarya özeti, temel robot kontrolleri ve tek tık RFID test tetikleri.
"""

import base64
import json
import math
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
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
<title>TEKNOFEST 2026 Otonom Forklift — Canlı Harita, RFID &amp; Kontrol Paneli</title>
<style>
  :root {
    --bg: #0e131b;
    --panel: #161d28;
    --panel2: #1c2533;
    --border: #2a374b;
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
    background: linear-gradient(90deg, #0c3559, #152238);
    border-bottom: 1px solid var(--border);
    padding: 8px 16px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    flex-wrap: wrap;
  }
  .brand { font-weight: 700; font-size: 15px; letter-spacing: 0.3px; }
  .brand span { color: var(--blue); }
  .badges { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }
  .badge {
    padding: 4px 10px;
    border-radius: 999px;
    font-size: 12px;
    font-weight: 600;
    background: var(--panel2);
    border: 1px solid var(--border);
  }
  .badge.ok { background: rgba(34,197,94,0.16); color: #86efac; border-color: rgba(34,197,94,0.45); }
  .badge.warn { background: rgba(245,158,11,0.16); color: #fcd34d; border-color: rgba(245,158,11,0.45); }
  .badge.err { background: rgba(239,68,68,0.22); color: #fca5a5; border-color: rgba(239,68,68,0.6); }

  main {
    flex: 1;
    display: grid;
    grid-template-columns: minmax(420px, 1.45fr) minmax(350px, 1fr);
    gap: 10px;
    padding: 10px;
    min-height: 0;
  }
  @media (max-width: 980px) {
    body { height: auto; overflow: auto; }
    main { grid-template-columns: 1fr; }
    .map-wrap { height: 56vh; }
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
    padding: 8px 12px;
    border-bottom: 1px solid var(--border);
    background: var(--panel2);
    font-size: 12px;
    font-weight: 700;
    color: var(--blue);
    text-transform: uppercase;
    letter-spacing: 0.5px;
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
  }
  .map-wrap {
    position: relative;
    flex: 1;
    background: #0a0f16;
    min-height: 360px;
  }
  canvas#mapCanvas {
    width: 100%;
    height: 100%;
    display: block;
  }
  .map-tools {
    display: flex;
    gap: 8px;
    font-size: 11px;
    color: var(--text);
    font-weight: 500;
    text-transform: none;
  }
  .map-tools label { display: flex; align-items: center; gap: 4px; cursor: pointer; }
  .map-legend {
    position: absolute;
    bottom: 8px;
    left: 8px;
    background: rgba(14,19,27,0.86);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 6px 10px;
    font-size: 11px;
    display: flex;
    gap: 10px;
    flex-wrap: wrap;
    pointer-events: none;
  }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }

  .right-col {
    display: flex;
    flex-direction: column;
    gap: 10px;
    min-height: 0;
    overflow-y: auto;
    padding-right: 2px;
  }
  .metrics-grid {
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    gap: 8px;
    padding: 10px;
  }
  .kpi {
    background: var(--panel2);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px;
    text-align: center;
  }
  .kpi .lbl { font-size: 10px; color: var(--muted); text-transform: uppercase; }
  .kpi .val { font-size: 18px; font-weight: 700; margin-top: 2px; font-variant-numeric: tabular-nums; }
  .kpi .sub { font-size: 10px; color: var(--muted); margin-top: 2px; }

  .status-body { padding: 10px 12px; font-size: 12px; display: flex; flex-direction: column; gap: 6px; }
  .state-banner {
    font-size: 14px;
    font-weight: 700;
    padding: 7px 10px;
    border-radius: 7px;
    background: rgba(56,189,248,0.12);
    border-left: 4px solid var(--blue);
  }
  .kv-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 6px 12px;
  }
  .kv { display: flex; justify-content: space-between; border-bottom: 1px dashed rgba(255,255,255,0.06); padding-bottom: 3px; }
  .kv span:first-child { color: var(--muted); }
  .kv span:last-child { font-weight: 600; font-variant-numeric: tabular-nums; }

  .rfid-body { padding: 8px 10px; display: flex; flex-direction: column; gap: 8px; }
  .rfid-trigger { display: flex; gap: 6px; flex-wrap: wrap; }
  .rfid-trigger input {
    flex: 1;
    min-width: 120px;
    background: #0d131c;
    border: 1px solid var(--border);
    color: var(--text);
    border-radius: 6px;
    padding: 6px 8px;
    font-size: 12px;
  }
  table.rfid-tbl {
    width: 100%;
    border-collapse: collapse;
    font-size: 11px;
  }
  table.rfid-tbl th, table.rfid-tbl td {
    text-align: left;
    padding: 4px 6px;
    border-bottom: 1px solid rgba(255,255,255,0.07);
  }
  table.rfid-tbl th { color: var(--muted); font-weight: 600; }
  .tbl-scroll { max-height: 165px; overflow-y: auto; }

  .ctrl-body { padding: 8px 10px; display: flex; flex-direction: column; gap: 8px; }
  .btn-row { display: flex; gap: 6px; flex-wrap: wrap; }
  button {
    border: 1px solid var(--border);
    background: var(--panel2);
    color: var(--text);
    padding: 6px 10px;
    border-radius: 6px;
    font-size: 12px;
    font-weight: 600;
    cursor: pointer;
    transition: opacity 0.15s;
  }
  button:hover { opacity: 0.88; }
  button:disabled { opacity: 0.35; cursor: not-allowed; }
  button.primary { background: #0284c7; border-color: #38bdf8; }
  button.success { background: #15803d; border-color: #22c55e; }
  button.danger { background: #b91c1c; border-color: #ef4444; }
  button.warn { background: #b45309; border-color: #f59e0b; }
  button.magenta { background: #86198f; border-color: #e879f9; }
  .plc-log {
    background: #0a0f16;
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 6px 8px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 10.5px;
    color: #86efac;
    max-height: 92px;
    overflow-y: auto;
    white-space: pre-wrap;
  }
</style>
</head>
<body>
<header>
  <div class="brand">TEKNOFEST 2026 Otonom Forklift — <span>Canlı Harita, RFID &amp; Kontrol Paneli</span></div>
  <div class="badges">
    <span id="bConn" class="badge warn">Bağlanıyor...</span>
    <span id="bPlc" class="badge">PLC: -</span>
    <span id="bDoor" class="badge">Kapı: KAPALI</span>
    <span id="bObs" class="badge ok">Engel: YOK</span>
    <span id="bEstop" class="badge ok">E-STOP: NORMAL</span>
    <span id="bBatt" class="badge ok">Batarya: %100</span>
  </div>
</header>

<main>
  <!-- SOL: CANLI 2B HARİTA + ROBOT + ROTA + RFID -->
  <section class="card">
    <div class="card-hdr">
      <span>Canlı Parkur &amp; 2B LiDAR Haritası (/map) + RFID İşaretçileri</span>
      <div class="map-tools">
        <label><input type="checkbox" id="chkMap" checked> /map</label>
        <label><input type="checkbox" id="chkScan" checked> LiDAR</label>
        <label><input type="checkbox" id="chkTrail" checked> İz</label>
        <label><input type="checkbox" id="chkOverlay" checked> Bölgeler</label>
        <label><input type="checkbox" id="chkRfid" checked> RFID</label>
      </div>
    </div>
    <div class="map-wrap">
      <canvas id="mapCanvas"></canvas>
      <div class="map-legend">
        <span><i class="dot" style="background:#f97316"></i>Forklift &amp; İz</span>
        <span><i class="dot" style="background:#38bdf8"></i>Aktif Rota</span>
        <span><i class="dot" style="background:#4ade80"></i>Canlı LiDAR</span>
        <span><i class="dot" style="background:#e879f9"></i>Sim RFID</span>
        <span><i class="dot" style="background:#facc15"></i>Harici/Test RFID</span>
        <span><i class="dot" style="background:#ef4444"></i>PLC Kapısı</span>
      </div>
    </div>
  </section>

  <!-- SAĞ: HIZ, SÜRE, DURUM, RFID TABLOSU VE KONTROLLER -->
  <section class="right-col">
    <!-- HIZ VE SÜRE GÖSTERGELERİ -->
    <div class="card">
      <div class="card-hdr">
        <span>Anlık Hız, Çatal ve Görev Süreleri</span>
        <span id="poseText" style="color:#cbd5e1;font-weight:500;text-transform:none">X:0.00 Y:0.00 Yaw:0°</span>
      </div>
      <div class="metrics-grid">
        <div class="kpi">
          <div class="lbl">Doğrusal Hız</div>
          <div class="val" id="vLin">0.00</div>
          <div class="sub">m/s</div>
        </div>
        <div class="kpi">
          <div class="lbl">Açısal Hız</div>
          <div class="val" id="vAng">0.00</div>
          <div class="sub">rad/s</div>
        </div>
        <div class="kpi">
          <div class="lbl">Aktif Görev</div>
          <div class="val" id="tActive" style="color:#38bdf8">00:00</div>
          <div class="sub">sn</div>
        </div>
        <div class="kpi">
          <div class="lbl">Toplam Süre</div>
          <div class="val" id="tTotal" style="color:#4ade80">00:00</div>
          <div class="sub">oturum</div>
        </div>
      </div>
    </div>

    <!-- GÖREV DURUMU VE TOLERANSLAR -->
    <div class="card">
      <div class="card-hdr">
        <span>Görev Durumu ve Hassasiyet Metrikleri</span>
        <span id="taskBadge" style="color:#fcd34d;text-transform:none">Görev: -</span>
      </div>
      <div class="status-body">
        <div class="state-banner" id="stateBanner">a) Göreve hazır bekleme durumu (idle)</div>
        <div class="kv-grid">
          <div class="kv"><span>Düğüm / Son QR</span><span id="kvNode">START / YOK</span></div>
          <div class="kv"><span>Yük / Çatal</span><span id="kvFork">YÜKSÜZ / 0.0 cm</span></div>
          <div class="kv"><span>Tekerlek (Sol/Sağ)</span><span id="kvWheels">0.0 / 0.0 rad/s</span></div>
          <div class="kv"><span>Engel Mesafesi</span><span id="kvObsDist">15.00 m</span></div>
          <div class="kv"><span>Rota Sapması (CTE)</span><span id="kvCte">0.00 cm</span></div>
          <div class="kv"><span>Hedef Hatası</span><span id="kvGoal">0.0 cm / 0.0°</span></div>
        </div>
        <div style="font-size:11px;color:#94a3b8" id="plcLast">PLC: Bekleniyor...</div>
      </div>
    </div>

    <!-- RFID OKUMA TABLOSU VE TEST TETİĞİ -->
    <div class="card">
      <div class="card-hdr">
        <span>Okunan RFID Etiketleri (Haritada Kalıcı)</span>
        <span id="rfidCount" style="color:#e879f9;text-transform:none">0 etiket</span>
      </div>
      <div class="rfid-body">
        <div class="rfid-trigger">
          <input type="text" id="rfidInput" placeholder="Test RFID ID (örn: RFID-TEST-01)" value="RFID-TEST-01">
          <button class="magenta" onclick="sendRfidTest()">RFID Oku (Test)</button>
          <button onclick="sendRfidTest('RFID-CHECKPOINT-99')">+ Checkpoint</button>
        </div>
        <div class="tbl-scroll">
          <table class="rfid-tbl">
            <thead>
              <tr><th>Etiket ID</th><th>Konum (X, Y)</th><th>Düğüm / Görev</th><th>Saat</th><th>#</th></tr>
            </thead>
            <tbody id="rfidTbody">
              <tr><td colspan="5" style="color:#64748b">Henüz RFID etiketi okunmadı...</td></tr>
            </tbody>
          </table>
        </div>
      </div>
    </div>

    <!-- KONTROL VE PLC LOG -->
    <div class="card">
      <div class="card-hdr">
        <span>Kontrol Paneli &amp; PLC Günlüğü</span>
        <span id="modeLbl" style="color:#86efac;text-transform:none">Mod: OTOMATİK</span>
      </div>
      <div class="ctrl-body">
        <div class="btn-row">
          <button class="success" onclick="sendCtrl('start_mission')">Görevi Başlat</button>
          <button class="danger" onclick="sendCtrl('estop_on')">ACİL STOP</button>
          <button class="primary" onclick="sendCtrl('estop_off')">E-Stop Sıfırla</button>
          <button class="warn" id="btnMode" onclick="toggleMode()">Manuel Mod</button>
          <button onclick="sendCtrl('low_battery')">Batarya %18</button>
        </div>
        <div class="btn-row" id="manualBar">
          <button class="mbtn" disabled onclick="sendManual(0.25,0)">İleri</button>
          <button class="mbtn" disabled onclick="sendManual(-0.20,0)">Geri</button>
          <button class="mbtn" disabled onclick="sendManual(0,0.45)">Sol</button>
          <button class="mbtn" disabled onclick="sendManual(0,-0.45)">Sağ</button>
          <button class="mbtn" disabled onclick="sendManual(0,0)">Dur</button>
          <button class="mbtn" disabled onclick="sendFork(0.15)">Çatal +</button>
          <button class="mbtn" disabled onclick="sendFork(0.0)">Çatal -</button>
        </div>
        <div class="plc-log" id="plcLog">PLC günlükleri bekleniyor...</div>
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

const ARENA = { minX: -7.6, maxX: 7.6, minY: -5.0, maxY: 5.0 };

function fmtTime(sec) {
  const s = Math.max(0, Math.floor(sec || 0));
  const m = Math.floor(s / 60);
  const r = s % 60;
  return String(m).padStart(2, '0') + ':' + String(r).padStart(2, '0');
}

function worldToCanvas(wx, wy, w, h) {
  const pad = 18;
  const spanX = ARENA.maxX - ARENA.minX;
  const spanY = ARENA.maxY - ARENA.minY;
  const scale = Math.min((w - 2 * pad) / spanX, (h - 2 * pad) / spanY);
  const cx = w / 2 + (wx - (ARENA.minX + ARENA.maxX) / 2) * scale;
  const cy = h / 2 - (wy - (ARENA.minY + ARENA.maxY) / 2) * scale;
  return { x: cx, y: cy, scale };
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
    const rowFlip = m.height - 1 - gy;
    for (let gx = 0; gx < m.width; gx++) {
      const valByte = raw.charCodeAt(gy * m.width + gx);
      const v = valByte > 127 ? valByte - 256 : valByte;
      const idx = (rowFlip * m.width + gx) * 4;
      if (v < 0) {
        d[idx] = 16; d[idx + 1] = 24; d[idx + 2] = 36; d[idx + 3] = 255;
      } else if (v >= 55) {
        d[idx] = 226; d[idx + 1] = 242; d[idx + 2] = 255; d[idx + 3] = 255;
      } else {
        d[idx] = 44; d[idx + 1] = 60; d[idx + 2] = 82; d[idx + 3] = 255;
      }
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
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 1.2;
      ctx.strokeRect(p.x - pw / 2, p.y - ph / 2, pw, ph);
    }
    if (label) {
      ctx.fillStyle = '#cbd5e1';
      ctx.font = 'bold 10px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(label, p.x, p.y + 3);
    }
  };

  // Dış duvar çerçevesi ve orta bölme
  ctx.strokeStyle = 'rgba(148,163,184,0.45)';
  ctx.lineWidth = 2;
  const tl = worldToCanvas(-7.0, 4.5, w, h);
  ctx.strokeRect(tl.x, tl.y, 14.0 * scale, 9.0 * scale);
  rect(0.0, 2.15, 0.30, 4.70, 'rgba(100,116,139,0.55)', null, '');
  rect(0.0, -3.15, 0.30, 2.70, 'rgba(100,116,139,0.55)', null, '');

  // PLC Kapı (anlık açık/kapalı)
  const doorPos = stateData ? (stateData.door_pos || 0.0) : 0.0;
  rect(0.0, -1.0 + doorPos, 0.14, 1.56, doorPos > 0.5 ? 'rgba(34,197,94,0.65)' : 'rgba(239,68,68,0.8)', '#fca5a5', '');

  // Başlangıç & Şarj
  rect(-5.2, -3.0, 1.4, 1.8, 'rgba(249,115,22,0.16)', 'rgba(249,115,22,0.6)', 'START');
  rect(-6.05, -3.0, 0.6, 0.8, 'rgba(34,197,94,0.16)', 'rgba(34,197,94,0.6)', 'ŞARJ');

  // Alma (A1..A3) ve Bırakma (B1..B3) bölgeleri + 1.5m şeritler
  [[-5.2, 'A1'], [-3.6, 'A2'], [-2.0, 'A3']].forEach(([ax, lbl]) => {
    rect(ax, 1.75, 0.08, 1.50, 'rgba(56,189,248,0.55)', null, '');
    rect(ax, 3.28, 0.70, 0.60, 'rgba(59,130,246,0.22)', 'rgba(96,165,250,0.7)', lbl);
  });
  [[2.2, 'B1'], [-1.0, 'B2'], [-3.2, 'B3']].forEach(([by, lbl]) => {
    rect(4.45, by, 1.50, 0.08, 'rgba(56,189,248,0.55)', null, '');
    rect(5.95, by, 0.75, 0.75, 'rgba(34,197,94,0.18)', 'rgba(74,222,128,0.7)', lbl);
  });

  // QR Noktaları
  const qrs = [
    ['q1',-5.2,-2.0],['q2',-5.2,1.0],['q3',-3.6,1.0],['q4',-2.0,1.0],
    ['q5',-1.3,-1.0],['q6',1.3,-1.0],['q7',3.7,-3.2],['q8',3.7,-1.0],['q9',3.7,2.2]
  ];
  qrs.forEach(([id, qx, qy]) => {
    const p = worldToCanvas(qx, qy, w, h);
    ctx.fillStyle = 'rgba(226,232,240,0.45)';
    ctx.fillRect(p.x - 3, p.y - 3, 6, 6);
    ctx.fillStyle = '#94a3b8';
    ctx.font = '9px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(id, p.x, p.y - 6);
  });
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
  ctx.fillStyle = '#0a0f16';
  ctx.fillRect(0, 0, w, h);

  // 1) Canlı /map OccupancyGrid
  if (document.getElementById('chkMap').checked && mapOffscreen && mapData) {
    const tl = worldToCanvas(mapData.origin_x, mapData.origin_y + mapData.height * mapData.resolution, w, h);
    const br = worldToCanvas(mapData.origin_x + mapData.width * mapData.resolution, mapData.origin_y, w, h);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapOffscreen, tl.x, tl.y, br.x - tl.x, br.y - tl.y);
  }

  // 2) Parkur bölmeleri
  if (document.getElementById('chkOverlay').checked) {
    drawArenaOverlay(w, h);
  }

  if (!stateData) return;
  const { scale } = worldToCanvas(0, 0, w, h);

  // 3) Robotun izlediği yol (Trail)
  if (document.getElementById('chkTrail').checked && stateData.trail && stateData.trail.length > 1) {
    ctx.beginPath();
    ctx.strokeStyle = 'rgba(249,115,22,0.75)';
    ctx.lineWidth = 2.2;
    stateData.trail.forEach(([tx, ty], i) => {
      const p = worldToCanvas(tx, ty, w, h);
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    });
    ctx.stroke();
  }

  // 4) Aktif Dijkstra rotası
  if (stateData.active_path && stateData.active_path.length > 1) {
    ctx.save();
    ctx.beginPath();
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.4;
    stateData.active_path.forEach(([px, py], i) => {
      const p = worldToCanvas(px, py, w, h);
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    });
    ctx.stroke();
    ctx.restore();
  }

  // 5) Canlı LiDAR noktaları
  if (document.getElementById('chkScan').checked && stateData.scan_pts) {
    ctx.fillStyle = 'rgba(74,222,128,0.8)';
    stateData.scan_pts.forEach(([sx, sy]) => {
      const p = worldToCanvas(sx, sy, w, h);
      ctx.fillRect(p.x - 1.5, p.y - 1.5, 3, 3);
    });
  }

  // 6) Kalıcı RFID Etiket İşaretçileri
  if (document.getElementById('chkRfid').checked && stateData.rfid_tags) {
    stateData.rfid_tags.forEach(tag => {
      const p = worldToCanvas(tag.map_x, tag.map_y, w, h);
      const isSim = tag.reader_source === 'sim_rfid';
      const col = isSim ? '#e879f9' : '#facc15';
      ctx.save();
      ctx.translate(p.x, p.y);
      ctx.rotate(Math.PI / 4);
      ctx.fillStyle = col;
      ctx.fillRect(-5.5, -5.5, 11, 11);
      ctx.strokeStyle = '#0e131b';
      ctx.lineWidth = 1.5;
      ctx.strokeRect(-5.5, -5.5, 11, 11);
      ctx.restore();

      // Etiket metin kutusu
      const txt = tag.tag_id;
      ctx.font = 'bold 10px sans-serif';
      const tw = ctx.measureText(txt).width + 8;
      ctx.fillStyle = 'rgba(14,19,27,0.88)';
      ctx.fillRect(p.x - tw / 2, p.y - 24, tw, 15);
      ctx.strokeStyle = col;
      ctx.lineWidth = 1;
      ctx.strokeRect(p.x - tw / 2, p.y - 24, tw, 15);
      ctx.fillStyle = '#ffffff';
      ctx.textAlign = 'center';
      ctx.fillText(txt, p.x, p.y - 13);
    });
  }

  // 7) Forklift gövdesi + çatallar + yön oku
  const rp = worldToCanvas(stateData.pose.x, stateData.pose.y, w, h);
  ctx.save();
  ctx.translate(rp.x, rp.y);
  ctx.rotate(-stateData.pose.yaw);
  const len = 0.80 * scale, wid = 0.58 * scale;
  const flen = 0.60 * scale;
  // Çatallar (-X yönü)
  ctx.fillStyle = stateData.is_loaded ? '#60a5fa' : '#94a3b8';
  ctx.fillRect(-len / 2 - flen, -0.18 * scale, flen, 0.08 * scale);
  ctx.fillRect(-len / 2 - flen,  0.10 * scale, flen, 0.08 * scale);
  if (stateData.is_loaded) {
    ctx.fillStyle = 'rgba(59,130,246,0.65)';
    ctx.strokeStyle = '#93c5fd';
    ctx.lineWidth = 1.4;
    ctx.fillRect(-len / 2 - flen, -0.32 * scale, flen, 0.64 * scale);
    ctx.strokeRect(-len / 2 - flen, -0.32 * scale, flen, 0.64 * scale);
  }
  // Şasi
  ctx.fillStyle = '#f97316';
  ctx.strokeStyle = '#fff7ed';
  ctx.lineWidth = 1.8;
  ctx.fillRect(-len / 2, -wid / 2, len, wid);
  ctx.strokeRect(-len / 2, -wid / 2, len, wid);
  // İleri (+X) yön oku
  ctx.beginPath();
  ctx.moveTo(len / 2 + 6, 0);
  ctx.lineTo(len / 2 - 4, -5);
  ctx.lineTo(len / 2 - 4, 5);
  ctx.closePath();
  ctx.fillStyle = '#ffffff';
  ctx.fill();
  ctx.restore();
}

function updateUI(d) {
  stateData = d;
  document.getElementById('bConn').textContent = 'ROS 2: CANLI';
  document.getElementById('bConn').className = 'badge ok';

  const bPlc = document.getElementById('bPlc');
  bPlc.textContent = d.plc_connected ? 'PLC: BAĞLI' : 'PLC: BEKLİYOR';
  bPlc.className = 'badge ' + (d.plc_connected ? 'ok' : 'warn');

  const bDoor = document.getElementById('bDoor');
  const doorOpen = (d.door_pos || 0) > 0.5;
  bDoor.textContent = doorOpen ? 'Kapı: AÇIK' : 'Kapı: KAPALI';
  bDoor.className = 'badge ' + (doorOpen ? 'ok' : 'warn');

  const bObs = document.getElementById('bObs');
  bObs.textContent = d.obstacle_detected ? `Engel: DUR (${d.min_obstacle_distance.toFixed(2)}m)` : 'Engel: YOK';
  bObs.className = 'badge ' + (d.obstacle_detected ? 'err' : 'ok');

  const bEstop = document.getElementById('bEstop');
  bEstop.textContent = d.emergency_stop_active ? 'E-STOP: AKTİF!' : 'E-STOP: NORMAL';
  bEstop.className = 'badge ' + (d.emergency_stop_active ? 'err' : 'ok');

  const bBatt = document.getElementById('bBatt');
  bBatt.textContent = `Batarya: %${d.battery_percentage.toFixed(1)}`;
  bBatt.className = 'badge ' + (d.battery_percentage < 25 ? 'err' : (d.battery_percentage < 50 ? 'warn' : 'ok'));

  document.getElementById('poseText').textContent =
    `X:${d.pose.x.toFixed(2)} m  Y:${d.pose.y.toFixed(2)} m  Yaw:${d.pose.yaw_deg.toFixed(1)}°`;
  document.getElementById('vLin').textContent = d.linear_speed.toFixed(2);
  document.getElementById('vAng').textContent = d.angular_speed.toFixed(2);
  document.getElementById('tActive').textContent = fmtTime(d.active_mission_sec);
  document.getElementById('tTotal').textContent = fmtTime(d.total_session_sec);

  document.getElementById('stateBanner').textContent = d.state_name || 'Bekleniyor...';
  document.getElementById('taskBadge').textContent = `Görev: ${d.pickup_target} → ${d.dropoff_target}`;
  document.getElementById('kvNode').textContent = `${d.current_node} / ${d.last_qr_id}`;
  document.getElementById('kvFork').textContent =
    `${d.is_loaded ? 'YÜKLÜ' : 'YÜKSÜZ'} / ${(d.fork_pos_m * 100).toFixed(1)} cm`;
  document.getElementById('kvWheels').textContent =
    `${d.left_wheel_vel.toFixed(1)} / ${d.right_wheel_vel.toFixed(1)} rad/s`;
  document.getElementById('kvObsDist').textContent = `${d.min_obstacle_distance.toFixed(2)} m`;
  document.getElementById('kvCte').textContent = `${(d.cross_track_error_m * 100).toFixed(2)} cm`;
  document.getElementById('kvGoal').textContent =
    `${(d.goal_position_error_m * 100).toFixed(1)} cm / ${d.goal_heading_error_deg.toFixed(1)}°`;
  document.getElementById('plcLast').textContent = `TX: ${d.last_plc_tx} | RX: ${d.last_plc_rx}`;

  manualActive = !!d.manual_switch_active;
  document.getElementById('modeLbl').textContent = manualActive ? 'Mod: MANUEL' : 'Mod: OTOMATİK';
  document.getElementById('btnMode').textContent = manualActive ? 'Otomatik Moda Geç' : 'Manuel Moda Geç';
  document.querySelectorAll('.mbtn').forEach(b => b.disabled = !manualActive);

  // RFID tablosu
  const tags = d.rfid_tags || [];
  document.getElementById('rfidCount').textContent = `${tags.length} etiket`;
  const tbody = document.getElementById('rfidTbody');
  if (tags.length === 0) {
    tbody.innerHTML = '<tr><td colspan="5" style="color:#64748b">Henüz RFID etiketi okunmadı...</td></tr>';
  } else {
    tbody.innerHTML = tags.slice().reverse().map(t =>
      `<tr>
        <td style="color:${t.reader_source === 'sim_rfid' ? '#e879f9' : '#facc15'};font-weight:700">${t.tag_id}</td>
        <td>(${t.map_x.toFixed(2)}, ${t.map_y.toFixed(2)})</td>
        <td>${t.active_node} / ${t.active_task}</td>
        <td>${t.read_time_str}</td>
        <td>${t.read_count}</td>
      </tr>`
    ).join('');
  }

  // PLC günlükleri
  if (d.plc_logs && d.plc_logs.length > 0) {
    const el = document.getElementById('plcLog');
    el.textContent = d.plc_logs.slice(-8).join('\n');
    el.scrollTop = el.scrollHeight;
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
      if (m.width > 0) {
        mapData = m;
        buildMapImage(m);
        renderCanvas();
      }
    }
  } catch (e) {}
}

async function sendRfidTest(forcedId) {
  const tagId = forcedId || document.getElementById('rfidInput').value.trim() || 'RFID-TEST-01';
  await fetch('/api/rfid_test', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ tag_id: tagId, source: 'dashboard_test' })
  });
  pollState();
}

async function sendCtrl(action) {
  await fetch('/api/control', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action })
  });
  pollState();
}

function toggleMode() {
  sendCtrl(manualActive ? 'mode_auto' : 'mode_manual');
}

async function sendManual(vx, wz) {
  await fetch('/api/control', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action: 'manual_vel', vx, wz })
  });
}

async function sendFork(height) {
  await fetch('/api/control', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action: 'fork_height', height })
  });
}

window.addEventListener('resize', renderCanvas);
setInterval(pollState, 200);
setInterval(pollMap, 800);
pollMap();
pollState();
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
        self.declare_parameter('spawn_y', -3.0)
        self.declare_parameter('spawn_yaw', 1.57079632679)

        self.web_host = str(self.get_parameter('web_host').value)
        self.web_port = int(self.get_parameter('web_port').value)
        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)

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
        self.plc_logs = []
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
        self.create_subscription(String, '/plc/log', self.plc_log_cb, 20)
        self.create_subscription(String, '/rfid/history_json', self.rfid_cb, latched_qos)

        self.pub_rfid_raw = self.create_publisher(String, '/rfid/raw_read', 10)
        self.pub_start = self.create_publisher(Bool, '/gui/start_mission', 10)
        self.pub_estop = self.create_publisher(Bool, '/hardware/emergency_stop', 10)
        self.pub_mode = self.create_publisher(Bool, '/hardware/mode_switch', 10)
        self.pub_battery = self.create_publisher(Float32, '/gui/set_battery', 10)
        self.pub_manual_vel = self.create_publisher(Twist, '/gui/manual_cmd_vel', 10)
        self.pub_fork_target = self.create_publisher(Float32, '/gui/fork_target_height', 10)

        self.httpd = None
        self.http_thread = threading.Thread(target=self._run_http_server, daemon=True)
        self.http_thread.start()

        lan_ip = get_lan_ip()
        self.get_logger().info(
            f'Canlı Web Kontrol Paneli Başlatıldı -> '
            f'Yerel: http://localhost:{self.web_port} | Ağ (Laptop/Tablet): http://{lan_ip}:{self.web_port}'
        )

    def status_cb(self, msg: RobotStatus):
        now = time.monotonic()
        with self.lock:
            self.status = msg
            self.active_mission_sec = float(msg.elapsed_time_sec)
            if msg.state_id != RobotStatus.STATE_IDLE:
                if self.session_start_mono is None:
                    self.session_start_mono = now
                self.total_session_sec = now - self.session_start_mono
            elif self.session_start_mono is not None and 'tamamlandı (3/3' not in (msg.last_plc_rx or ''):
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

    def plc_log_cb(self, msg: String):
        with self.lock:
            self.plc_logs.append(msg.data)
            if len(self.plc_logs) > 40:
                self.plc_logs = self.plc_logs[-40:]

    def rfid_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.rfid_tags = data.get('tags', [])
        except Exception:
            pass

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
                'state_name': st.state_name or 'a) Göreve hazır bekleme durumu (idle)',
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
                'plc_connected': bool(st.plc_connected),
                'last_plc_tx': st.last_plc_tx or '-',
                'last_plc_rx': st.last_plc_rx or '-',
                'trail': list(self.trail_pts),
                'active_path': list(self.active_path_pts),
                'scan_pts': list(self.scan_pts),
                'rfid_tags': list(self.rfid_tags),
                'plc_logs': list(self.plc_logs[-15:]),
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
        source = str(data.get('source', 'dashboard_test')).strip() or 'dashboard_test'
        payload = json.dumps({'tag_id': tag_id, 'source': source}, ensure_ascii=False)
        self.pub_rfid_raw.publish(String(data=payload))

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
            self.get_logger().error(f'Web kontrol paneli sunucu hatası: {exc}')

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

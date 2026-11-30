#!/usr/bin/env bash
# =============================================================================
# TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
# Canlı Sistem, Topic, Servis ve Şartname Kriterleri Doğrulama Scripti
# =============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

echo "=== [1] AKTİF ROS 2 DÜĞÜMLERİ (NODES) ==="
ros2 node list

echo "=== [2] AKTİF ROS 2 TOPIC LİSTESİ ==="
ros2 topic list

echo "=== [3] AKTİF ROS 2 SERVİS LİSTESİ ==="
ros2 service list | grep -E "plc|mission|controller" || true

echo "=== [4] ANLIK ROBOT DURUMU VE TOLERANS TELEMETRİSİ (/robot/status) ==="
ros2 topic echo /robot/status --once

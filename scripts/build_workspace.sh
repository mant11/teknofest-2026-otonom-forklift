#!/usr/bin/env bash
# =============================================================================
# TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
# ROS 2 Humble Çalışma Alanı (Workspace) Derleme ve Doğrulama Scripti
# =============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"
cd "$WS_DIR"

echo "======================================================================"
echo "[1/3] ROS 2 Humble Ortamı Yükleniyor..."
echo "======================================================================"
source /opt/ros/humble/setup.bash

echo "======================================================================"
echo "[2/3] Python Düğümleri Çalıştırma İzinleri Ayarlanıyor ve Derleniyor..."
echo "======================================================================"
chmod +x src/forklift_perception/forklift_perception/*.py || true
chmod +x src/forklift_control/forklift_control/*.py || true
chmod +x src/forklift_bringup/launch/*.py || true

colcon build --symlink-install

echo "======================================================================"
echo "[3/3] Derlenen Paketler Doğrulanıyor..."
echo "======================================================================"
source "$WS_DIR/install/setup.bash"
ros2 pkg list | grep -E "forklift_(interfaces|description|gazebo|perception|control|bringup)|ika_kontrol|sanayi_load_sim"

echo "======================================================================"
echo "[BAŞARILI] Tüm ROS 2 paketleri derlendi."
echo "Ortamı yüklemek için: source install/setup.bash"
echo "======================================================================"

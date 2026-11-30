#!/usr/bin/env bash
# =============================================================================
# TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
# Ubuntu 22.04.5 LTS + ROS 2 Humble + Gazebo Fortress Bağımlılık Kurulum Scripti
# =============================================================================
set -e

echo "======================================================================"
echo "[1/3] APT Paket Listesi Güncelleniyor..."
echo "======================================================================"
sudo apt-get update

echo "======================================================================"
echo "[2/3] ROS 2 Humble, Gazebo Fortress ve ros2_control Paketleri Kuruluyor..."
echo "======================================================================"
sudo apt-get install -y \
  ros-humble-ros-gz \
  ros-humble-ros-gz-sim \
  ros-humble-ros-gz-bridge \
  ros-humble-ign-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-map-server \
  ros-humble-cv-bridge \
  ros-humble-tf2-ros \
  ros-humble-rviz2 \
  python3-opencv \
  python3-tk \
  python3-colcon-common-extensions \
  python3-rosdep \
  tmux

echo "======================================================================"
echo "[3/3] rosdep Bağımlılık Kontrolü Çalıştırılıyor..."
echo "======================================================================"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"
cd "$WS_DIR"

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init || true
fi
rosdep update
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y

echo "======================================================================"
echo "[TAMAMLANDI] Tüm bağımlılıklar başarıyla kuruldu."
echo "Şimdi './scripts/build_workspace.sh' komutunu çalıştırabilirsiniz."
echo "======================================================================"

#!/usr/bin/env bash
# Teknofest 2026 Otonom Forklift — Tek Tıkla Simülasyon + Canlı İzleme Başlatıcı
set -euo pipefail

ROS_DISTRO_SETUP="/opt/ros/humble/setup.bash"
WS_SETUP="$HOME/ros2_ws/install/setup.bash"
DASHBOARD_URL="http://localhost:8085"
SIM_LOG="/tmp/forklift_sim_bringup.log"
AUTO_LOG="/tmp/forklift_mission_autonomy.log"
DETACH_MODE="${1:-}"

cleanup_stale_processes() {
  local pids
  pids=$(ps -eo pid,cmd | awk '
    /ign gazebo|parameter_bridge|robot_state_publisher|sim_bringup\.launch\.py|mission_autonomy\.launch\.py|dashboard_web_node|hybrid_mission_node|rfid_mapper_node|obstacle_monitor_node|safety_auditor_node|plc_server_sim_node|live_map_builder_node|qr_and_line_node|localization_node/ && !/awk/ {print $1}
  ' | tr '\n' ' ')
  if [ -n "${pids// }" ]; then
    echo "[1/4] Önceki oturum süreçleri kapatılıyor..."
    kill -TERM $pids 2>/dev/null || true
    sleep 1
    kill -KILL $pids 2>/dev/null || true
    sleep 0.5
  else
    echo "[1/4] Temiz ortam doğrulandı."
  fi
}

cleanup_stale_processes

# ROS 2 ve çalışma alanı ortamını yükle
set +u
source "$ROS_DISTRO_SETUP"
source "$WS_SETUP"
set -u

echo "[2/4] Gazebo simülasyonu başlatılıyor (log: $SIM_LOG)..."
: > "$SIM_LOG"
: > "$AUTO_LOG"

setsid ros2 launch forklift_bringup sim_bringup.launch.py >"$SIM_LOG" 2>&1 < /dev/null &
SIM_PID=$!

# Controller'ların hazır olmasını bekle (en fazla 25 sn)
for _ in $(seq 1 50); do
  if grep -q "Configured and activated diff_drive_controller" "$SIM_LOG" 2>/dev/null \
     && grep -q "Configured and activated fork_lift_controller" "$SIM_LOG" 2>/dev/null; then
    break
  fi
  sleep 0.5
done
sleep 1

echo "[3/4] Görev, RF keşif, güvenlik ve web panel düğümleri başlatılıyor (log: $AUTO_LOG)..."
setsid ros2 launch forklift_bringup mission_autonomy.launch.py >"$AUTO_LOG" 2>&1 < /dev/null &
AUTO_PID=$!

# Web paneli ayağa kalkana kadar bekle
PANEL_READY=0
for _ in $(seq 1 40); do
  if curl -fsS "$DASHBOARD_URL/api/state" >/dev/null 2>&1; then
    PANEL_READY=1
    break
  fi
  sleep 0.5
done

echo "[4/4] Canlı izleme paneli açılıyor: $DASHBOARD_URL"
if [ "$PANEL_READY" -eq 1 ]; then
  if command -v xdg-open >/dev/null 2>&1; then
    nohup bash -c "xdg-open '$DASHBOARD_URL' || true" >/dev/null 2>&1 &
  fi
  echo "Sistem hazır — Simülasyon (PID=$SIM_PID) ve görev düğümleri (PID=$AUTO_PID) çalışıyor."
  echo "Canlı Panel: $DASHBOARD_URL"
else
  echo "Bilgi: Panel başlatma sürüyor, tarayıcıdan erişebilirsiniz: $DASHBOARD_URL"
fi

if [ "$DETACH_MODE" = "--detach" ]; then
  exit 0
fi

trap 'echo "Kapatılıyor..."; kill -TERM -"$AUTO_PID" -"$SIM_PID" 2>/dev/null || true; sleep 1; cleanup_stale_processes; exit 0' INT TERM

echo "Simülasyonu durdurmak için bu pencerede Ctrl+C yapabilirsiniz."
tail -n 20 -f "$AUTO_LOG"

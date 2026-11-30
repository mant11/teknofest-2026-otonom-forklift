#!/usr/bin/env bash
# =============================================================================
# TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
# Tmux ile 3 Terminalli Sıralı Otomatik Başlatma Scripti (6sn ve 3sn gecikmeli)
# =============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"
SESSION="teknofest_forklift"

tmux has-session -t $SESSION 2>/dev/null && tmux kill-session -t $SESSION

tmux new-session -d -s $SESSION -n "sim"
tmux send-keys -t $SESSION:0.0 "cd $WS_DIR && source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch forklift_bringup sim_bringup.launch.py" C-m

tmux split-window -h -t $SESSION:0
tmux send-keys -t $SESSION:0.1 "cd $WS_DIR && sleep 6 && source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch forklift_bringup mapping_slam.launch.py" C-m

tmux split-window -v -t $SESSION:0.1
tmux send-keys -t $SESSION:0.2 "cd $WS_DIR && sleep 9 && source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch forklift_bringup mission_autonomy.launch.py" C-m

tmux select-layout -t $SESSION:0 main-vertical
tmux attach-session -t $SESSION

#!/usr/bin/env bash
# 4つのファイル (wall_distance_node.py, cam_sample.py, motion_controller.py + motion_params.yaml)
# を1つのコマンドで同時起動し、Ctrl+C で安全にすべて停止するランチャースクリプト

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ROS 2 Jazzy 環境が未読み込みであれば読み込む
if [ -f /opt/ros/jazzy/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
fi

PIDS=()

cleanup() {
  echo ""
  echo "[run_all] 全ノードを停止しています..."
  for pid in "${PIDS[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      # motion_controller.py の停止処理 (速度0送信) を確実に実行するため SIGINT を送る
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
  echo "[run_all] 全ノードを停止しました。"
}

trap cleanup INT TERM EXIT

echo "[run_all] 1/3 wall_distance_node.py を起動します..."
python3 "$SCRIPT_DIR/wall_distance_node.py" &
PIDS+=($!)

echo "[run_all] 2/3 cam_sample.py を起動します..."
python3 "$SCRIPT_DIR/cam_sample.py" &
PIDS+=($!)

# センサー・カメラノードの起動を少し待ってから移動制御ノードを起動する
sleep 1

echo "[run_all] 3/3 motion_controller.py (motion_params.yaml) を起動します..."
python3 "$SCRIPT_DIR/motion_controller.py" \
  --ros-args --params-file "$SCRIPT_DIR/motion_params.yaml" "$@" &
PIDS+=($!)

echo "[run_all] すべて起動しました。停止するには Ctrl+C を押してください。"
wait

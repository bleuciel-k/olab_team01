#!/usr/bin/env bash
# 4つのファイル (wall_distance_node.py, cam_sample.py, motion_controller.py + motion_params.yaml)
# をラズパイ上でオンボード起動し、Ctrl+C または `bash run_all.sh stop` で確実に停止するランチャースクリプト。
# - `bash run_all.sh`        : ROS トピック (/image_raw) を低解像度でオンボード処理 (ヘッドレス)
# - `bash run_all.sh camera` : カメラデバイス (/dev/video0) を直接低解像度キャプチャしてオンボード処理
# - `bash run_all.sh viewer` : PC 側で軽量 JPEG デバッグ画像 (/sign_debug/compressed) を表示
# - `bash run_all.sh stop`   : 全ノード停止 + 停止指令 (/cmd_vel = 0) 送信

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ROS 2 Jazzy 環境が未読み込みであれば読み込む
if [ -f /opt/ros/jazzy/setup.bash ]; then
  # shellcheck disable=SC1091
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
fi

send_stop_cmd() {
  # ロボットに停止指令 (速度 0) を直接送信する
  if command -v ros2 >/dev/null 2>&1; then
    timeout 3 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
      >/dev/null 2>&1 || true
  fi
}

# `bash run_all.sh stop` で別ターミナルからも即時停止できるようにする
if [ "${1:-}" = "stop" ]; then
  echo "[run_all] 実行中のノードを停止し、ロボットに停止指令を送信します..."
  pkill -INT -f "motion_controller.py|wall_distance_node.py|cam_sample.py|debug_viewer.py" 2>/dev/null || true
  sleep 0.5
  pkill -KILL -f "motion_controller.py|wall_distance_node.py|cam_sample.py|debug_viewer.py" 2>/dev/null || true
  send_stop_cmd
  echo "[run_all] 停止しました。"
  exit 0
fi

# `bash run_all.sh viewer` で PC 側から軽量デバッグ映像を表示する
if [ "${1:-}" = "viewer" ]; then
  shift
  echo "[run_all] debug_viewer.py を起動します..."
  exec python3 "$SCRIPT_DIR/debug_viewer.py" "$@"
fi

CAM_SOURCE_ARGS=()
if [ "${1:-}" = "camera" ]; then
  shift
  CAM_SOURCE_ARGS=(-p source_mode:=camera)
fi

PIDS=()
CLEANED_UP=0

cleanup() {
  if [ "$CLEANED_UP" -eq 1 ]; then
    return
  fi
  CLEANED_UP=1

  echo ""
  echo "[run_all] 全ノードを停止し、停止指令を送信しています..."
  for pid in "${PIDS[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done

  sleep 0.5

  for pid in "${PIDS[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -KILL "$pid" 2>/dev/null || true
    fi
  done

  wait 2>/dev/null || true
  send_stop_cmd
  echo "[run_all] 全ノードを停止しました。"
}

trap cleanup INT TERM EXIT

echo "[run_all] 1/3 wall_distance_node.py を起動します..."
python3 "$SCRIPT_DIR/wall_distance_node.py" &
PIDS+=($!)

echo "[run_all] 2/3 cam_sample.py (低解像度・ラズパイ内判定モード) を起動します..."
python3 "$SCRIPT_DIR/cam_sample.py" --ros-args \
  -p show_image:=false \
  -p process_width:=320 \
  -p process_fps:=10.0 \
  -p publish_debug_image:=true \
  "${CAM_SOURCE_ARGS[@]}" &
PIDS+=($!)

# センサー・カメラノードの起動を少し待ってから移動制御ノードを起動する
sleep 1

echo "[run_all] 3/3 motion_controller.py (motion_params.yaml) を起動します..."
python3 "$SCRIPT_DIR/motion_controller.py" \
  --ros-args --params-file "$SCRIPT_DIR/motion_params.yaml" "$@" &
PIDS+=($!)

echo "[run_all] すべて起動しました。停止するには Ctrl+C または別ターミナルで 'bash run_all.sh stop' を実行してください。"
wait

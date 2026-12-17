#!/usr/bin/env bash
# 4つのファイル (wall_distance_node.py, cam_sample.py, motion_controller.py + motion_params.yaml)
# を1つのコマンドで同時起動し、Ctrl+C または `bash run_all.sh stop` で確実に停止するランチャースクリプト

set -u

if [ "${1:-}" = "usb-check" ]; then
  if command -v lsusb >/dev/null; then
    lsusb -t
  fi
  if command -v vcgencmd >/dev/null; then
    vcgencmd get_throttled
  fi
  set -o pipefail
  dmesg | grep -Ei 'usb.*(disconnect|reset|error|bandwidth)|under.?voltage|over.?current|uvcvideo|no space left'
  result=("${PIPESTATUS[@]}")
  if [ "${result[0]}" -ne 0 ]; then
    echo 'Run on the Pi with kernel log access (sudo dmesg).' >&2
    exit 1
  fi
  exit 0
fi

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
  pkill -INT -f "motion_controller.py|wall_distance_node.py|cam_sample.py" 2>/dev/null || true
  sleep 0.5
  pkill -KILL -f "motion_controller.py|wall_distance_node.py|cam_sample.py" 2>/dev/null || true
  send_stop_cmd
  echo "[run_all] 停止しました。"
  exit 0
fi

if ! command -v ros2 >/dev/null; then
  echo "[run_all] ROS 2를 찾을 수 없습니다. ROS 2 환경이 설정된 라즈베리파이에서 실행하세요." >&2
  exit 1
fi

PIDS=()
NAMES=()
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

start_camera() {
  local prefix
  prefix=$(ros2 pkg prefix camera_ros) || exit 1
  exec "$prefix/lib/camera_ros/camera_node" --ros-args \
    -r __node:=camera -p width:=320 -p height:=240 \
    -p 'FrameDurationLimits:=[100000,100000]' -p jpeg_quality:=75 \
    -p qos_overrides./camera/image_raw.publisher.reliability:=best_effort \
    -p qos_overrides./camera/image_raw.publisher.history:=keep_last \
    -p qos_overrides./camera/image_raw.publisher.depth:=1 \
    -p qos_overrides./camera/image_raw/compressed.publisher.reliability:=best_effort \
    -p qos_overrides./camera/image_raw/compressed.publisher.history:=keep_last \
    -p qos_overrides./camera/image_raw/compressed.publisher.depth:=1
}

if [ "${1:-}" = "camera" ]; then
  start_camera
fi

if ! python3 -c 'import rclpy, cv2, cv_bridge, sensor_msgs.msg, nav_msgs.msg, geometry_msgs.msg, std_msgs.msg'; then
  echo "[run_all] Python에서 위 모듈을 불러올 수 없습니다. ROS 2 환경과 OpenCV 설치를 확인하세요." >&2
  exit 1
fi

# Check publishers only. A waiting subscriber also appears in ros2 topic list.
if [ -z "${IMAGE_TOPIC:-}" ]; then
  echo "[run_all] 기존 카메라 토픽을 확인합니다..."
  IMAGE_TOPIC=$(python3 - <<'PY'
import time
import rclpy

rclpy.init()
node = rclpy.create_node('maze_camera_discovery')
try:
    time.sleep(2)
    for topic in ('/image_raw', '/camera/image_raw',
                  '/image_raw/compressed', '/camera/image_raw/compressed'):
        if node.count_publishers(topic):
            print(topic)
            break
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
  ) || exit 1
fi

trap cleanup EXIT
trap 'exit 0' INT TERM

if [ -z "$IMAGE_TOPIC" ]; then
  if ros2 pkg prefix camera_ros >/dev/null 2>&1; then
    IMAGE_TOPIC=/camera/image_raw
    echo "[run_all] camera_ros 드라이버를 시작합니다."
    start_camera &
    PIDS+=($!)
    NAMES+=(camera_ros)
  else
    IMAGE_TOPIC=/image_raw
    echo "[run_all] camera_ros가 없어 기존 /image_raw 발행을 기다립니다." >&2
  fi
fi
echo "[run_all] 카메라 입력 $IMAGE_TOPIC"

echo "[run_all] 1/3 wall_distance_node.py を起動します..."
python3 "$SCRIPT_DIR/wall_distance_node.py" &
PIDS+=($!)
NAMES+=(wall_distance_node.py)

echo "[run_all] 2/3 cam_sample.py を起動します..."
python3 "$SCRIPT_DIR/cam_sample.py" --ros-args \
  -p "image_topic:=$IMAGE_TOPIC" -p "show_image:=${SHOW_IMAGE:-false}" &
PIDS+=($!)
NAMES+=(cam_sample.py)

# センサー・カメラノードの起動を少し待ってから移動制御ノードを起動する
sleep 1

echo "[run_all] 3/3 motion_controller.py (motion_params.yaml) を起動します..."
python3 "$SCRIPT_DIR/motion_controller.py" \
  --ros-args --params-file "$SCRIPT_DIR/motion_params.yaml" "$@" &
PIDS+=($!)
NAMES+=(motion_controller.py)

echo "[run_all] 종료하려면 Ctrl+C 또는 bash run_all.sh stop"
while true; do
  for index in "${!PIDS[@]}"; do
    if ! kill -0 "${PIDS[$index]}" 2>/dev/null; then
      wait "${PIDS[$index]}"
      result=$?
      echo "[run_all] ${NAMES[$index]} 종료 (코드 $result). 전체 주행을 중지합니다." >&2
      exit "$result"
    fi
  done
  sleep 0.2
done
